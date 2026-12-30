"""What is painted on the road: crosswalks, stop lines, arrows and the kind and color of the lane lines.

core.cc lays the road camera picture flat on the road and keeps a map of the paint; this file turns that map into a few
clean shapes. For drawing only. Places are x (ahead) and y (left positive here, right positive in the message), metres.
"""
import ctypes
import math
from pathlib import Path

import numpy as np

from openpilot.selfdrive.carrot.road_marks import calm, colors, dashes, posts, road, tidy
from openpilot.selfdrive.carrot.road_marks.beside import LOOKS, TINGED
from openpilot.selfdrive.carrot.road_marks.shapes import CELL as FINE, COLS, ROWS, Finder

CELL, X0, X1, SIDE = .1, 7., 43., 10.
AHEAD = X1 - 1.                       # up to where paint is read off the map
BEHIND = -8.                          # lane lines are looked at from .. on
STEP = .1                             # along a lane line
CROSSWALK, STOP, ARROW, SYMBOL = 'crosswalk', 'stopLine', 'arrow', 'symbol'
# how much it has to look like it; a straight stem looks like many things
LIKE = {'diamond': .6, 'straight': .76, 'left': .67, 'right': .67, 'straightLeft': .74, 'straightRight': .74}
COLORS = 'white', 'yellow', 'blue'
floats = np.ctypeslib.ndpointer(np.float32, flags='C')


def kind_of(name):
  return SYMBOL if name == 'diamond' else ARROW


def library(path=None):
  lib = ctypes.CDLL(str(path or Path(__file__).parent / 'road_marks_aarch64.so'))      # build.sh makes it, the Jetson has no compiler
  pointer, number = ctypes.c_void_p, ctypes.c_int
  lib.rm_new.restype, lib.rm_new.argtypes = pointer, [number, number, ctypes.c_float, ctypes.c_float, ctypes.c_float]
  lib.rm_free.restype, lib.rm_free.argtypes = None, [pointer]
  lib.rm_place.restype, lib.rm_place.argtypes = None, [pointer, floats, floats, number, number, number, number]
  lib.rm_see.restype, lib.rm_see.argtypes = None, [pointer, pointer, pointer, floats, floats, floats, number, floats, floats]
  lib.rm_read.restype, lib.rm_read.argtypes = None, [pointer, floats, number, floats]
  lib.rm_parts.restype, lib.rm_parts.argtypes = number, [pointer, floats, floats, floats, number, floats, number]
  posts.bind(lib)
  road.bind(lib)
  return lib


def turned(a, b=0.):
  """difference of two directions of a line, -90 .. 90 degrees"""
  return (a - b + math.pi / 2) % math.pi - math.pi / 2


class Thing:
  """one painted thing, at its place in the world"""
  __slots__ = ('name', 'kind', 'p', 'heading', 'length', 'width', 'color', 'trust', 'hits', 'miss', 'shape')

  def __init__(self, kind, p, heading, length, width, color, trust, shape=None):
    self.name, self.kind, self.p, self.heading, self.length, self.width = 0, kind, p, heading, length, width
    self.color, self.trust, self.hits, self.miss, self.shape = color, trust, 1, 0, shape


UNSEEN = 40.                          # m without a look at it, until nobody is told any more what kind of line it is
HOLD, WHITE = .8, .3                  # s a lane line must look otherwise before it is shown so, and a yellow one when it is white for certain
ANOTHER = 3.                          # s after that it is another line, a lane begins beside us: what it looks like is shown soon, too
LAMPS_END = 110., .10                 # m after the last lamps: until then daylight from the end of a tunnel mixes with theirs; or so much bluer than grey
RIM = 1., .7                          # m from the edge of the road, and how unsure that may be: nobody paints a blue line there
TURNED = .7                           # rad: lines seen before belong to another road
PAIRS = 'doubleSolid', 'solidDashed', 'dashedSolid'
PITCH = np.arange(.8, 1.41, .02)      # m from one bar of a crosswalk to the next
GILT = (22., .37), (28., .47)         # so bright is the road in the dark, and so yellow a line there that is neither white nor yellow: more so below lamps
SPREAD = .06, 1.                      # how unsure that is, of itself and by the grain
GRAIN, ONCE, WHOLE = 1.5, 2., 2.5     # it has to be so much brighter than the road; what one look may say of it at most, and what all of them do
LINE = 10                             # steps of 2 cm: no lane line looks wider from close by, real ones mostly 4 to 8
FADED = .03, .05                      # yellower than the road, and than grey: white paint is hardly ever both, worn yellow paint is
REDDEN = 2.5                          # what lacks blue is so yellow at most: the lamps of a car are red, and what is red lacks little of it


class LaneLine:
  def __init__(self, y):
    self.y, self.full, self.age, self.on = y, None, 0, None
    self.latest = None                            # how much of it was there at the last look
    self.color, self.double, self.sides, self.close, self.tint, self.waits = np.zeros(2), 0., np.ones(2), 0, 0., 0
    self.where = 0.                               # how far the car had come when it was last looked at closely
    self.black, self.mate, self.met = 0., 0., None          # along(): white and black dashes in turn; how sure a broken line beside it is, and
    self.stood = -1e3                             # on which side and how far off that is; how far the car had come then
    self.shown, self.other, self.since = {}, {}, {}
    self.toward = None                            # which way the car went when paint was last seen here
    self.near = 0.                                # how far it had come when there was paint, last
    self.read = 0.                                # and when its color was told
    self.gilt = -1.                               # and when it was yellow or blue on the map or from afar
    self.turned = -1e3                            # when it was yellow and then white
    self.blank = 2                                # so many looks at its color are missing until that is told
    self.dashes = dashes.Dashes()

  @property
  def unread(self):
    """whether its color is to be seen anew before anybody may go by it"""
    return bool(self.blank or self.read <= self.gilt)

  def turning(self, now):
    """whether a yellow line has become a white one just now"""
    return now - self.turned < ANOTHER

  def forget(self):
    """what it looked like"""
    self.dashes.forget()
    self.full, self.age, self.color, self.double, self.sides, self.close, self.tint = None, 0, np.zeros(2), 0., np.ones(2), 0, 0.
    self.shown, self.other, self.since = {}, {}, {}
    self.black, self.mate, self.met, self.stood, self.blank = 0., 0., None, -1e3, 2
    self.toward = None

  def hold(self, what, value, now, wait=HOLD):
    """what is shown: another value only once it has been told for a while"""
    old = self.shown.get(what)
    if old is None or value == old:
      self.shown[what], self.other[what] = value, None
    elif self.other.get(what) != value:
      self.other[what], self.since[what] = value, now
    elif now - self.since[what] > wait:
      self.shown[what], self.other[what] = value, None
      if value == 'white':                        # what it was like before tells nothing of this one
        self.turned, self.full, self.age = now, self.latest, min(self.age, 4)
        self.shown.pop('style', None)
    return self.shown[what]


class RoadMarks:
  def __init__(self, lib):
    self.lib, self.core, self.finder, self.posts = lib, None, Finder(), posts.Posts(lib)
    self.road = road.Road(lib)
    self.tidy, self.calm, self.colors = tidy.Tidy(), calm.Calm(), colors.Colors()
    self.rows, self.cols = round((X1 - X0) / CELL), round(2 * SIDE / CELL)
    self.pose = np.zeros(3)
    self.time, self.speed, self.turn = None, 0., 0.
    self.changes = 0                              # to which side the model says that we change lanes: 1 left, -1 right
    self.plan, self.signal = None, 0             # since when and where the model is going to go, in the world; what the driver signals: 1 left, -1 right
    self.traffic = []                             # x, y (left positive) and m/s along the road of others who drive
    self.scale, self.way, self.gone = .95, 0., 0.
    self.gray = [np.array([-.03, -.015])] * 12      # what color the road had lately
    self.turned = 0                                 # which of the yellow lines was looked at last
    self.pale = 0.                                  # and white paint, against the road: below 0 where the sky alone lights it
    self.lamps, self.lit = -1e3, 0                  # how far the car had come when lamps last lit the road; for how many looks they have
    self.rims = []
    self.day = True                                 # neither the dark nor lamps color white paint
    self.things, self.lines, self.names = [], [], 0
    self.placed = None
    self.looks = 0

  def __del__(self):
    if getattr(self, 'core', None):
      self.lib.rm_free(self.core)
      self.core = None

  def reset(self):
    if self.core:
      self.lib.rm_free(self.core)
    self.core = self.lib.rm_new(self.rows, self.cols, CELL, X0, SIDE)
    self.things, self.lines, self.looks = [], [], 0
    self.posts.posts = []
    self.colors.reset()
    self.road.reset()
    self.tidy.reset()
    self.tidy.crossroads.reset()                        # their places were in the world of before
    self.plan = None
    self.calm.reset()

  def beyond(self, turned=False):
    """a crossing is behind us: the lines of the next lanes are not those of before. After a turn none of them is"""
    for line in self.lines if turned else (self.lines[0], self.lines[3]) if len(self.lines) == 4 else ():
      line.forget()
    self.road.beyond()

  # ---- where the camera sees what ----
  def place(self, view_from_road, intrinsics, width, height, stride, uv_stride=None):
    """view_from_road: 3 x 4, x ahead, y left, z up from the road under the camera"""
    key = np.round(view_from_road, 4).tobytes(), width, height, stride, uv_stride
    if key == self.placed:
      return
    if self.core is None:
      self.reset()
    self.placed, self.view, self.stride, self.uv_stride = key, intrinsics @ view_from_road, stride, uv_stride or stride
    self.limits = width, .79 * height
    x = X0 + (np.arange(self.rows) + .5) * CELL
    y = (np.arange(self.cols) + .5) * CELL - SIDE
    x, y = np.meshgrid(x, y, indexing='ij')
    m = intrinsics @ view_from_road
    uv = np.empty((self.rows, self.cols, 4, 2), np.float32)
    for q, (a, b) in enumerate(((-.25, -.25), (-.25, .25), (.25, -.25), (.25, .25))):
      u, v, w = (m[i, 0] * (x + a * CELL) + m[i, 1] * (y + b * CELL) + m[i, 3] for i in range(3))
      w = np.maximum(w, .1)
      uv[:, :, q, 0], uv[:, :, q, 1] = u / w, v / w
    u, v = uv[:, :, 0, 0], uv[:, :, 0, 1]
    edge = np.minimum(np.minimum(u - 4, width - 5 - u), np.minimum(v - 4, .79 * height - v))
    weight = np.clip(edge / (.05 * width), 0, 1) * 160 / np.maximum(x * x + y * y, 90) ** 1.5
    self.posts.place(m, width, height)
    self.lib.rm_place(self.core, uv, np.ascontiguousarray(weight, np.float32), width, height, stride, uv_stride or stride)

  # ---- the car's own way ----
  def move(self, t, speed, turn):
    """speed m/s, turn rad/s (left positive) at time t (s)"""
    if self.time is not None and 0 < t - self.time < .5:
      dt, h = t - self.time, self.pose[2] + self.turn * (t - self.time) / 2
      way = self.speed * self.scale * dt
      self.pose += (way * math.cos(h), way * math.sin(h), self.turn * dt)
      self.way += way
      self.gone += way
    elif self.time is not None:       # time jumped: nothing known any more
      self.reset()
      self.placed = None
    self.time, self.speed, self.turn = t, speed, turn

  def world(self, x, y):
    px, py, h = self.pose
    c, s = math.cos(h), math.sin(h)
    return np.stack([px + c * x - s * y, py + s * x + c * y], -1)

  def ahead(self, p):
    c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
    d = np.asarray(p) - self.pose[:2]
    return np.stack([c * d[..., 0] + s * d[..., 1], c * d[..., 1] - s * d[..., 0]], -1)

  # ---- one picture ----
  def means(self, way):
    """the way the model is going to take from here: x, y (left positive), or None"""
    self.plan = None if way is None else (self.time or 0., self.world(*way))

  def see(self, picture, uv_offset, x, lines, probs, edges, stds, cars):
    """picture: its bytes (NV12), the color plane from uv_offset on. x: places of the model's points; lines, edges: their y (left
    positive); cars: x, y (left positive) of the others"""
    if self.core is None or self.placed is None:
      return False
    grid = X0 + (np.arange(self.rows) + .5) * CELL
    side = np.empty((self.rows, 2), np.float32)
    for n, sign in ((0, 1), (1, -1)):
      unsure = 1 - np.clip((1.25 - stds[n]) / .6, 0, 1)
      side[:, n] = np.interp(grid, x, edges[n]) + sign * (1.2 * unsure - .1)
    cars = np.asarray([c for c in cars if 0 < c[0] < X1 + 5], np.float32).reshape(-1, 2)
    usual = np.array([np.percentile([g[0] for g in self.gray], 60), np.percentile([g[1] for g in self.gray], 30)], np.float32)
    now = np.zeros(5, np.float32)
    at = picture.ctypes.data
    self.lib.rm_see(self.core, at, at + uv_offset, self.pose.astype(np.float32), side, cars, len(cars), usual, now)
    self.light, self.usual = float(now[0]), usual
    self.shot = picture, uv_offset, cars
    way = self.way                                # back, when it is less than nothing
    if .5 < way < 6 and now[4] > 250 and self.light > 30:      # the picture's metre is not quite that of the wheels: the camera's height is a guess
      self.scale = min(max(self.scale + .03 * float(np.clip(now[3] / now[4] / way, -.2, .2)), .88), 1.03)
    self.way = 0.
    if self.looks % 5 == 0 and self.speed > 1:
      self.gray = (self.gray + [now[1:3].copy()])[-200:]
    self.looks += 1
    lit = now[0] > 8 and now[1] < colors.LAMPS and now[2] < -.4 * now[1]      # red ground is not blue either, but red above all
    self.lit = min(self.lit + 1, 5) if lit else max(self.lit - 1, 0)
    if self.lit > 3:
      self.lamps = self.gone
    elif now[2] - now[1] < -LAMPS_END[1]:           # the sky lights it again
      self.lamps = -1e3
    was, self.day = self.day, self.light > 25 and self.gone - self.lamps > LAMPS_END[0]
    self.road.day = self.day
    if self.day and not was:                        # what was seen before tells nothing of a color
      self.road.tint *= .1
      for line in self.lines:
        line.tint = 0.
    self.rims = [float(np.interp(8., x, edge)) for edge, std in zip(edges, stds, strict=True) if std < RIM[1]]
    self.lanes(x, lines, probs, picture, uv_offset)
    self.posts.see(picture, uv_offset, self.stride, self.uv_stride, self, x, lines, probs, edges, stds, cars)
    self.colors.see(self, picture, uv_offset, x, lines, probs, cars)
    moved = min(abs(way), 10.)
    going = self.tidy.going(self, road.AHEAD)
    self.road.sides.goes(abs(way))
    self.road.see(picture, uv_offset, self.stride, self.uv_stride, self.view, self.limits, x, lines, probs, self.light, usual[0], going,
                  self.colors.bands)
    for line, here, prob in zip(self.lines, self.road.here, probs, strict=True) if self.road.found and self.day else ():
      for d, _, yellow in self.road.found:            # beside a pale curb the comb sees the color better, but not in the dark
        if yellow and prob > .4 and line.tint > .08 and abs(d - here) < .3:
          line.color[0] += .3 * min(moved / 2., 1.) * (1 - line.color[0])      # not again and again while we stand
    for n in (0, 3) if self.day else ():              # and the lines of the next lanes are too far to the side for more than a few looks from close by
      near = [hue for d, hue in self.road.hues if abs(d - self.road.here[n]) < .45]
      if near and probs[n] > .4 and not .1 < near[0] < .2:
        line = self.lines[n]
        line.color[0] += .25 * ((near[0] > .2) - line.color[0])
        if near[0] > .3 and line.color[0] > .5:
          line.shown['color'], line.other['color'] = 'yellow', None
    for k in (0, 1):
      if self.golden(k) or self.road.sides.tinged(k):
        self.lines[1 + k].gilt = self.gone
    slow = self.speed < 24                          # nobody paints crosswalks and stop lines where it goes faster
    if slow:
      self.parts(x, lines, probs, edges)
    self.tidy.follow(self, x, lines, probs, edges, stds, moved)
    self.twins(picture, uv_offset)
    if slow:
      self.stop_lines(x, lines, probs)
    self.tidy.look(self)
    return True

  def spots(self, p):
    """where in the picture places on the road are, and whether they are to be seen there"""
    x, y = p[..., 0], p[..., 1]
    u, v, w = (self.view[i, 0] * x + self.view[i, 1] * y + self.view[i, 3] for i in range(3))
    ok, w = w > .5, np.maximum(w, .5)
    u, v = u / w, v / w
    ok &= (u > 2) & (u < self.limits[0] - 3) & (v > 2) & (v < self.limits[1] - 1)
    for ahead, aside in self.shot[2]:             # there is a car in front of it
      if ahead > 1:
        ok &= (x < ahead - 1.2) | (np.abs(y - aside * x / ahead) > 1.4 * x / ahead)
    return np.where(ok, u, 2.).astype(int), np.where(ok, v, 2.).astype(int), ok

  def colors_at(self, u, v):
    """brightness, U and V"""
    picture, uv_offset, _ = self.shot
    at = uv_offset + v // 2 * self.uv_stride + u // 2 * 2
    return tuple(picture[k].astype(float) for k in (v * self.stride + u, at, at + 1))

  def read(self, p):
    p = np.ascontiguousarray(p.reshape(-1, 2), np.float32)
    out = np.empty((len(p), 4), np.float32)
    self.lib.rm_read(self.core, p, len(p), out)
    return out

  # ---- lane lines ----
  def lanes(self, x, lines, probs, picture, uv_offset):
    """what the paint along each lane line of the model looks like"""
    at = np.arange(BEHIND, AHEAD, STEP)
    across = np.arange(-.44, .45, .04)
    old, used, found = self.lines, set(), []
    for y, prob in zip(lines, probs, strict=True):
      here = float(np.interp(8., x, y))
      near = min(((abs(o.y - here), n) for n, o in enumerate(old) if n not in used), default=(9., -1))
      line = old[near[1]] if near[0] < .9 else LaneLine(here)
      if near[0] < .9:
        used.add(near[1])
      line.y, line.prob = here, float(prob)
      found.append(line)
      line.at, line.on = at, None
      if prob < .2:
        continue
      way = np.interp(at, x, y)
      way[at < 0] = way[at >= 0][0] + at[at < 0] * (np.interp(6., x, y) - np.interp(0., x, y)) / 6
      slope = np.gradient(way, STEP)
      n = 1 / np.sqrt(1 + slope * slope)
      px, py = at[:, None] - slope[:, None] * n[:, None] * across, way[:, None] + n[:, None] * across
      got = self.read(self.world(px, py)).reshape(len(at), len(across), 4)
      paint, seen = got[..., 0], got[..., 3].mean(1) > .5
      soft = (paint + np.roll(paint, 1, 1) + np.roll(paint, -1, 1)) / 3
      peak, top = soft.argmax(1), soft.max(1)
      wide = (paint > .5 * np.maximum(top, .3)[:, None]).sum(1) * .04
      top = np.where(wide < .62, top, 0)      # a stop line or a crosswalk, not the lane line
      steady = np.ones(len(at), bool)
      steady[3:-3] = np.abs(peak[6:] - peak[:-6]) < 4      # paint that crosses is something else
      on = (np.convolve(top, np.ones(3) / 3, 'same') > .2) & steady
      on = closed(closed(on, 6, True), 6, False)
      line.on, line.seen = on, seen
      near_ = seen & (at > 0) & (at < 34)
      if near_.sum() < 60:
        continue
      if line.toward is not None and abs(self.pose[2] - line.toward) > TURNED:
        line.forget()                             # that one was on the road we have left
      line.age += 1
      f = max(.06, 1 / line.age)
      full = line.latest = float(on[near_].mean())
      if full > .1:
        line.near = self.gone
      elif line.dashes.sure(self.gone):           # too faint for that, but a stroke now and then at even steps
        line.near = max(line.near, line.dashes.looks[-1])
      line.full = full if line.full is None else line.full + f * (full - line.full)
      line.waits += 1
    self.lines = found
    for n in (1, 2):                      # the lines of our own lane: is it certain that they are dashed? By day only of a worn one
      if found[n].on is not None and found[n].prob > .4 and (self.light < colors.DAY or (found[n].full or 0.) < .15):
        found[n].dashes.look(self.gone, self.even(x, lines[n]))
    # one of them a look, the one that waits longest
    todo = [n for n, line in enumerate(found) if line.prob > .4 and line.on is not None and line.waits]
    if todo:
      n = max(todo, key=lambda n: (found[n].close < 4) * 2 * (n in (1, 2)) + found[n].waits)
      found[n].waits = 0
      self.close_up(found[n], x, lines[n], picture, uv_offset)
    own = [line for line in found[1:3] if line.prob > .4]      # and one of our lane's two all along
    if own and self.light > 25:                               # in the dark a wet road has streaks of all kinds
      line = min(own, key=lambda line: line.stood)
      self.follow_along(line, x, lines[found.index(line)], picture)

  def even(self, x, y):
    at = np.arange(dashes.FROM, dashes.TO, dashes.STEP)
    way = np.interp(at, x, y)
    way[at < 0] += at[at < 0] * (np.interp(6., x, y) - np.interp(0., x, y)) / 6
    slope = np.gradient(way, dashes.STEP)
    n = 1 / np.sqrt(1 + slope * slope)
    got = self.read(self.world(at[:, None] - slope[:, None] * n[:, None] * dashes.ACROSS, way[:, None] + n[:, None] * dashes.ACROSS))
    got = got.reshape(len(at), len(dashes.ACROSS), 4)
    paint = got[..., 0]
    top, wide = paint.max(1), (paint > .5 * np.maximum(paint.max(1), .3)[:, None]).sum(1) * .08
    return dashes.even(np.where(wide < .62, top, 0.), dashes.ACROSS[paint.argmax(1)], got[..., 3].mean(1) > .5)

  def follow_along(self, line, x, y, picture):
    """what along() says of it, from several looks at several places"""
    got = self.along(x, y, picture)
    if got is None:
      return
    new, line.stood = min(abs(self.gone - line.stood) / 2., 1.), self.gone
    black, side, _, off = got
    line.black += .35 * new * (black - line.black)
    if side and line.color[0] < .5:       # beside a yellow line there is a gutter or a second yellow one
      if line.met is not None and line.met[0] == side and abs(line.met[1] - off) < .12:
        line.met = side, line.met[1] + .3 * (off - line.met[1])
        line.mate = min(line.mate + new, 5.)
      else:
        line.mate -= new
        if line.mate <= 0:
          line.met, line.mate = (side, off), new
    else:
      line.mate = max(line.mate - .5 * new, 0.)

  def close_up(self, line, x, y, picture, uv_offset):
    """the line's pixels nearby, 2 cm apart: its color, one stripe or two and which of them is broken"""
    ahead = np.arange(8.2, 17., .25)
    across = np.arange(-.6, .61, .02)
    way = np.interp(ahead, x, y)
    slope = np.gradient(way, .25)
    m, px, py = self.view, ahead[:, None] - slope[:, None] * across, way[:, None] + across
    u, v, w = (m[i, 0] * px + m[i, 1] * py + m[i, 3] for i in range(3))
    u, v = (u / w).astype(int), (v / w).astype(int)
    good = ((u > 2) & (u < self.limits[0] - 3) & (v > 2) & (v < self.limits[1])).all(1)
    if good.sum() < 12:
      return
    u, v = u[good], v[good]
    raw = picture[v * self.stride + u].astype(np.float32) - 16
    bare = raw - np.median(raw, 1)[:, None]
    flat = np.zeros_like(bare)
    flat[:, 1:-1] = (bare[:, :-2] + bare[:, 1:-1] + bare[:, 2:]) / (3 * (self.light + 7))
    rows = np.flatnonzero(flat.max(1) > .12)
    if len(rows) < 6:
      return
    # every row moved until it fits the middle of all
    n, shift = len(across), np.zeros(len(rows), int)
    wide = np.pad(np.clip(flat[rows], 0, 1), ((0, 0), (12, 12)))
    windows = np.lib.stride_tricks.sliding_window_view(wide, n, 1)
    heavy = (np.clip(flat[rows], 0, 1) * np.arange(n)).sum(1) / np.maximum(np.clip(flat[rows], 0, 1).sum(1), 1e-3)
    shift = np.clip(np.round(heavy - np.median(heavy)).astype(int), -12, 12) + 12
    for _ in range(3):
      mean = windows[np.arange(len(rows)), shift].mean(0)
      shift = (windows @ (mean - mean.mean())).argmax(1)
    fit = windows[np.arange(len(rows)), shift]
    mean = np.median(fit, 0)
    top = mean.max()
    if top < .1:
      return
    edge = np.flatnonzero(np.diff(np.concatenate([[False], mean > .5 * top, [False]]).astype(int))).reshape(-1, 2)
    stripes = [(a, b) for a, b in edge if 3 <= b - a <= 20]
    line.close, line.toward = line.close + 1, self.pose[2]
    f = max(.2, 1 / line.close)
    new, line.where = min(abs(self.gone - line.where) / 9., 1.), self.gone      # how much of what is looked at here has not been before
    if line.close > 6:
      f *= min(1., .1 + 3 * new)      # while we stand it is the same paint again and again, and who walks over it
    two = len(stripes) == 2 and .16 < (sum(stripes[1]) - sum(stripes[0])) * .01 < .55
    if two:                           # which of the two is there all the way (left first)
      whole = np.clip(np.pad(flat, ((0, 0), (12, 12))), 0, 1)
      base = np.full(len(whole), 12)
      base[rows] = shift
      on = [np.mean([whole[q, base[q] + a:base[q] + b].mean() > .4 * top for q in range(len(whole))]) for a, b in stripes[::-1]]
      line.sides += f * (np.array(on) - line.sides)

    def seen(columns):                # how yellow, how bright and how little blue, in every row
      at = np.clip(np.asarray(columns)[None] + shift[:, None] - 12, 0, n - 1)
      us, vs = np.take_along_axis(u[rows], at, 1), np.take_along_axis(v[rows], at, 1)
      at_color = uv_offset + vs // 2 * self.uv_stride + us // 2 * 2
      blue = picture[at_color].astype(np.float32)
      return np.median(picture[at_color + 1] - blue, 1), np.median(np.take_along_axis(raw[rows], at, 1), 1), 128 - np.median(blue, 1)

    def beside(a, b):
      return *seen(range(a, b)), *seen([a - 6, a - 5, a - 4, b + 3, b + 4, b + 5])

    def tinted(a, b):                 # against the ground beside it: concrete, lamps and evening light color all of the road
      hue, light, pale, ground, dark, under = beside(a, b)
      told, blue = (float(np.median((v - w) / (np.maximum(light - dark, 0) + 8))) for v, w in ((hue, ground), (pale, under)))
      return min(told, REDDEN * max(blue, 0.))
    best = max(edge, key=lambda e: mean[e[0]:e[1]].sum())
    sure = f if two or line.close < 6 else f / 2     # one of the two can be hidden: posts stand on it, cars, worn paint
    if two:
      each = [tinted(a, b) for a, b in stripes]
      if max(each) > .2 and min(each) < min(.27, .5 * max(each)):     # a yellow line and the pale gutter beside it, no double line
        two, best = False, stripes[each.index(max(each))]
    line.double += sure * (two - line.double)
    hue, light, _ = seen(range(*best))
    own, tint = float(np.median(hue / (np.maximum(light, 0) + 8))) - float(self.usual[1] - self.usual[0]), tinted(*best)
    day = self.day                    # a wet road and lamps color white paint too
    if day and top > .3 and tint < .1 and line in self.lines[1:3]:
      self.pale += .1 * (max(tint, -.25) - self.pale)
    faded = tint > FADED[0] and own > FADED[1]
    tint -= min(self.pale, 0.) if day and tint > self.pale else 0.
    if day and self.lit:                          # it may be lamps, as in the mouth of a tunnel: until that is known a color tells nothing
      return
    if tint < -.2 and any(abs(line.y - rim) < RIM[0] for rim in self.rims):
      return                                      # snow that lies along the curb, in the shade
    # paint that stands out and is as grey as the road, or is yellow for certain: the line that was here has ended, a lane may begin beside us.
    # In the shade or worn it tells less, and what is wider may be the bars of a crosswalk or snow
    grey = top > .45 and tint < .08
    bold = grey and best[1] - best[0] <= LINE and not faded
    if day and (tint > .24 or grey):
      f = max(f, (.75 if bold else .6) * new)
    line.tint = tint if bold else line.tint + f * (tint - line.tint)      # the comb goes by it, and is not to call this line yellow again
    f = max(f, .5 * line.blank)                   # all of the first look, half of the second one
    line.color[1] += f * ((day and tint < -.3 and own < -.3) - line.color[1])
    if not (day and tint < .1 and own > .05 and not bold):      # a faded yellow one, or one beside a pale curb: it tells nothing
      was = line.color[0] > .5
      if day:
        line.color[0] += f * ((tint > .19) - line.color[0])
      else:
        hue, light, pale, ground, dark, under = (float(np.sort(v)[len(v) // 5:len(v) - len(v) // 5].mean()) for v in beside(*best))
        told, bright = colors.gilded(hue, light, ground, dark)
        told = min(told, REDDEN * max(colors.gilded(pale, light, under, dark)[0], 0.))
        if bright < GRAIN:                        # no color is to be told of that
          return
        told = min(max(.25 * (told / bright - np.interp(self.light, *zip(*GILT, strict=True))) / (SPREAD[0] ** 2 + (SPREAD[1] / bright) ** 2), -ONCE), ONCE)
        line.color[0] = min(max((.5 if line.blank > 1 else line.color[0]) + min(1., .1 + 3 * new) * told / (2 * WHOLE), 0.), 1.)
      line.blank, line.read = max(line.blank - 1, 0), self.gone
      if day and line.close > 5 and was != (line.color[0] > .5):
        line.double, line.sides = float(two), np.ones(2)      # it is another line: what the one before it was like tells nothing of it

  # ---- everything else ----
  def parts(self, x, lines, probs, edges):
    lo, hi = self.ahead_box()
    way = []
    at = np.arange(X0 - 1, AHEAD, .06)
    for y, prob in zip(lines, probs, strict=True):
      if prob > .3:
        yy = np.interp(at, x, y)
        way.append(np.concatenate([self.world(at, yy), (np.arctan(np.gradient(yy, .06)) + self.pose[2])[:, None]], 1))
    way = np.ascontiguousarray(np.concatenate(way) if way else np.zeros((0, 3)), np.float32)
    out = np.empty((400, 16), np.float32)
    count = self.lib.rm_parts(self.core, lo, hi, way, len(way), out, len(out))
    middle = (lines[1] + lines[2]) / 2 if min(probs[1], probs[2]) > .3 else (edges[0] + edges[1]) / 2
    found, spots = [], []
    night = self.light < 28
    for o in out[:count]:
      p, area = o[:2].astype(float), float(o[2])
      sxx, sxy, syy = map(float, o[3:6])
      heading = .5 * math.atan2(2 * sxy, sxx - syy)
      root = math.hypot((sxx - syy) / 2, sxy)
      length, width = math.sqrt(12 * ((sxx + syy) / 2 + root)), math.sqrt(12 * max((sxx + syy) / 2 - root, 1e-4))
      full = area / (length * width)
      look, trust = float(o[8]), float(o[9])
      ax, ay = self.ahead(p)
      if look < .2 or trust < 2.5e-5 or ax > AHEAD:
        continue
      road = self.pose[2] + math.atan(float(np.interp(ax + 1, x, middle) - np.interp(ax - 1, x, middle)) / 2)
      off = abs(turned(heading, road))
      by = min([abs(ay - float(np.interp(ax, x, y))) for y, pr in zip(lines, probs, strict=True) if pr > .3], default=9.)
      rim = min(abs(ay - float(np.interp(ax, x, e))) for e in edges)
      color = 'yellow' if o[6] > .45 else 'blue' if o[7] > .5 else 'white'
      kind = None
      if full > .74 and .28 < width < 1. and 1.2 < length < 8 and off < 1.05 and not (off < .35 and (by < .45 or rim < .5) and width < .42):
        kind = CROSSWALK              # one bar of it, if there are more
      elif not night and by > .5 and rim > .6 and 1. < length < 9 and .1 < area < 6 and look > .3 and trust > 1e-4:
        spots.append((p, trust))
        continue
      if kind is None or night and look < .3:
        continue
      found.append(Thing(kind, p, heading, length, width, color, trust * full))
    self.follow(found, (CROSSWALK,))
    alone = [a for a in found if a.kind == CROSSWALK and not any(b is not a and math.hypot(*(b.p - a.p)) < 1.6 for b in found)]
    spots += [(a.p, a.trust) for a in alone if not night]      # a side of a diamond
    self.arrows(spots, x, lines, probs, middle)

  def arrows(self, spots, x, lines, probs, middle):
    """arrows and diamonds, looked at again as they come nearer"""
    old = [b for b in self.things if b.shape is not None]
    for b in old:
      ax = float(self.ahead(b.p)[0])
      if not X0 + .5 < ax < 24:
        continue
      a = self.arrow(b.p, .7, x, lines, probs, middle)
      if a is None or a.shape[2] < LIKE.get(a.shape[0], .71) - .05:
        b.miss += 1
        continue
      b.hits, b.miss = b.hits + 1, 0
      if a.trust > .9 * b.trust or a.shape[0] == b.shape[0] and a.trust > .6 * b.trust:
        b.kind, b.shape, b.trust = a.kind, a.shape, max(a.trust, .9 * b.trust)
        b.p, b.heading = a.p, a.heading
    self.things = [b for b in self.things if b.shape is None or b.miss < 2]
    for p, _ in sorted(spots, key=lambda v: -v[1])[:6]:
      if any(math.hypot(*(b.p - p)) < 3.2 for b in self.things if b.shape is not None):
        continue
      a = self.arrow(p, 1.5, x, lines, probs, middle)
      if a is not None and a.shape[2] > LIKE.get(a.shape[0], .71):
        self.names += 1
        a.name = self.names
        self.things.append(a)

  def arrow(self, p, reach, x, lines, probs, middle):
    """what looks most like an arrow or a diamond around p"""
    ax, ay = map(float, self.ahead(p))
    at = [float(np.interp(ax, x, y)) for y, pr in zip(lines, probs, strict=True) if pr > .3]
    lane = next(((a + b) / 2 for a, b in zip(at, at[1:], strict=False) if a > ay > b and a - b < 4.8), None)
    if abs(ay) > 6 or any(abs(ay - v) < .6 for v in at) or lane is not None and abs(ay - lane) > .9:
      return None
    slope = float(np.interp(ax + 2, x, middle) - np.interp(ax - 2, x, middle)) / 4
    n = round(reach / FINE)
    way = (np.arange(ROWS + 2 * n) + .5 - ROWS / 2 - n) * FINE
    a, b = np.meshgrid(way, (np.arange(COLS) + .5 - COLS / 2) * FINE, indexing='ij')
    q = self.read(self.world(ax + a, ay + b + a * slope))[:, 0].reshape(len(way), COLS)
    like, on, off, name, scale, aside, row = self.finder.find(q)
    if on - off < .22 or off > .3 * on or lane is None and like < .8:
      return None
    mid = (row - n) * FINE
    if kind_of(name) == ARROW:        # a stripe of the pavement goes on before and behind it, an arrow does not
      half, w = 2.5 * scale, np.array([-.1, 0., .1])
      more = []
      for ends in (np.arange(-half - 1.7, -half - .45, .15), np.arange(half + .45, half + 1.7, .15)):
        a, b = np.meshgrid(mid + ends, aside + w, indexing='ij')
        more.append(self.read(self.world(ax + a, ay + b + a * slope))[:, 0].mean())
      if min(more) > .3 * on:
        return None
      if name.startswith('straight'):  # a dash has no head
        a, b = np.meshgrid(mid + scale * np.array([1., 1.15, 1.3, 1.45]), .23 * (.5 + .5 * scale) * np.array([1., -1.]), indexing='ij')
        if self.read(self.world(ax + a, ay + aside + b + a * slope)).reshape(4, 2, 4)[..., 0].mean(0).min() < .35 * on:
          return None
    trust = 160 / max((ax + mid) ** 2, 90) ** 1.5
    kind = kind_of(name)
    place = self.world(ax + mid, ay + aside + mid * slope)
    return Thing(kind, place, self.pose[2] + math.atan(slope), 5 * scale, 1., 'white', like * trust ** .5, (name, scale, like))

  def stop_lines(self, x, lines, probs):
    """paint right across a lane, as thick as a stop line"""
    at = np.arange(X0 + .3, 32., .1)
    lanes = self.tidy.lanes(at)
    if lanes is None:
      lanes = {n: (np.interp(at, x, lines[n]), np.interp(at, x, lines[n + 1])) for n in range(3) if min(probs[n], probs[n + 1]) > .35}
    left = []
    for n, (a, b) in lanes.items():
      if not 2.3 < np.median(a - b) < 5:
        continue
      share = np.linspace(.14, .86, 12)
      y = a[:, None] + (b - a)[:, None] * share
      got = self.read(self.world(np.repeat(at[:, None], 12, 1), y)).reshape(len(at), 12, 4)
      left.append((n, a, b, got))
    found = []
    for n, a, b, got in left:
      paint = got[..., 0]
      if (paint.max(0) > .2).sum() < 9:
        continue                      # nothing that goes all the way across
      best = None
      for tilt in range(-10, 11, 2):  # the line may lie askew: rows moved against each other
        move = np.round(tilt * (np.linspace(1, -1, 12))).astype(int)
        row = np.arange(len(at))[:, None] + move
        ok = (row >= 0) & (row < len(at))
        v = np.where(ok, paint[row.clip(0, len(at) - 1), np.arange(12)], 0)
        cover = np.sort(v, 1)[:, 1:4].mean(1)      # nearly everywhere across the lane
        k = int(cover.argmax())
        if best is None or cover[k] > best[0]:
          best = float(cover[k]), k, tilt, cover, (v > .15).mean(1)
      top, k, tilt, cover, share = best
      if top < .34:
        continue
      lo = hi = k
      while lo > 0 and cover[lo - 1] > .5 * top:
        lo -= 1
      while hi < len(at) - 1 and cover[hi + 1] > .5 * top:
        hi += 1
      thick = (hi - lo + 1) * .1
      if not .2 <= thick <= 1.1 or lo == 0 or hi == len(at) - 1:
        continue
      if max(share[max(lo - 16, 0):max(lo - 4, 1)].mean(), share[min(hi + 5, len(at) - 1):hi + 17].mean()) > .22:
        continue                      # a row of letters: more of them before or behind it
      mid = (at[lo] + at[hi]) / 2
      ya, yb = float(np.interp(mid, at, a)), float(np.interp(mid, at, b))
      slope = tilt * .1 * 2 / (.72 * (ya - yb))
      p0, p1 = self.world(mid + slope * (ya - yb) / 2, ya - .1), self.world(mid - slope * (ya - yb) / 2, yb + .1)
      trust = 160 / max(mid * mid, 90) ** 1.5
      dx, dy = p0 - p1
      found.append(Thing(STOP, (p0 + p1) / 2, math.atan2(dy, dx), math.hypot(dx, dy), min(max(thick - .1, .35), .6), 'white', trust * trust * top))
    self.follow(found, (STOP,))

  def ahead_box(self):
    c = np.array([[a, b] for a in (X0, AHEAD) for b in (-SIDE, SIDE)])
    p = self.world(c[:, 0], c[:, 1])
    return p.min(0).astype(np.float32), p.max(0).astype(np.float32)

  def follow(self, found, kinds):
    used = set()
    old = [b for b in self.things if b.kind in kinds]
    for a in found:
      reach = .4 if a.kind == CROSSWALK else 1.6
      best = min(((math.hypot(*(a.p - b.p)), n) for n, b in enumerate(old) if n not in used), default=(9., -1))
      if best[0] > reach:
        self.names += 1
        a.name = self.names
        self.things.append(a)
        continue
      b = old[best[1]]
      used.add(best[1])
      b.hits, b.miss = b.hits + 1, 0
      f = min(.5, a.trust / (a.trust + 1.5 * b.trust))
      b.p = b.p + f * (a.p - b.p)
      b.heading += f * turned(a.heading, b.heading)
      b.length, b.width = b.length + f * (a.length - b.length), b.width + f * (a.width - b.width)
      if a.color != b.color and a.trust >= .8 * b.trust:
        b.color = a.color
      b.trust = max(b.trust, a.trust)
    for n, b in enumerate(old):
      if n not in used:
        ax, ay = self.ahead(b.p)
        b.miss += X0 + 2 < ax < 28 and abs(ay) < 7
    here = self.pose[:2]
    self.things = [b for b in self.things if b.miss < 2 + min(b.hits, 4) and math.hypot(*(b.p - here)) < 75 and self.ahead(b.p)[0] > -25]
    if CROSSWALK in kinds:
      self.once()

  def once(self):
    """of a bar kept twice the better look stays"""
    bars = [b for b in self.things if b.kind == CROSSWALK]
    if len(bars) < 2:
      return
    p = np.array([b.p for b in bars])
    head, length, width, trust = np.array([(b.heading, b.length, b.width, b.trust) for b in bars]).T
    d = p[None] - p[:, None]
    c, s = np.cos(head)[:, None], np.sin(head)[:, None]
    aside, along = np.abs(d[..., 1] * c - d[..., 0] * s), np.abs(d[..., 0] * c + d[..., 1] * s)
    same = (aside < .3 * (width[:, None] + width)) & (along < .45 * (length[:, None] + length)) & (np.abs(turned(head[:, None], head)) < .35)
    worse = (same & ((trust > trust[:, None]) | (trust == trust[:, None]) & (np.arange(len(bars)) < np.arange(len(bars))[:, None]))).any(1)
    gone = {id(b) for b, w in zip(bars, worse, strict=True) if w}
    self.things = [b for b in self.things if id(b) not in gone]

  # ---- what to show ----
  def crosswalks(self):
    """bars that stand side by side, made one regular crosswalk"""
    bars = [b for b in self.things if b.kind == CROSSWALK]
    if len(bars) < 4:
      return []
    p, h, size = np.array([b.p for b in bars]), np.array([b.heading for b in bars]), np.array([b.length for b in bars])
    d, c, s = p[None] - p[:, None], np.cos(h)[:, None], np.sin(h)[:, None]      # from the first to the second
    along, across = np.abs(d[..., 0] * c + d[..., 1] * s), np.abs(d[..., 1] * c - d[..., 0] * s)
    alike = np.abs(turned(h[:, None], h)) <= .3
    alike &= np.minimum(size[:, None], size) > .5 * np.maximum(size[:, None], size)
    beside = alike & (across > .5) & (across < 2.6) & (along < .3 + .45 * across) & (np.hypot(d[..., 0], d[..., 1]) < 2.6)
    left, out = set(range(len(bars))), []
    while left:
      todo, group = [left.pop()], []
      while todo:
        a = todo.pop()
        group.append(bars[a])
        for n in [n for n in left if beside[a, n]]:
          left.discard(n)
          todo.append(n)
      if len(group) >= 4:
        out.append(self.regular(group))
    return out

  def regular(self, group):
    w = np.array([b.trust * min(b.hits, 6) for b in group])
    head = group[int(w.argmax())].heading
    head += middle_of(np.array([turned(b.heading, head) for b in group]), w)
    u, n = np.array([math.cos(head), math.sin(head)]), np.array([-math.sin(head), math.cos(head)])
    p = np.array([b.p for b in group])
    o = p.mean(0)
    across, along = (p - o) @ n, (p - o) @ u
    order = np.argsort(across)
    across, along, w = across[order], along[order], w[order]
    group = [group[i] for i in order]
    pairs = [(along[j] - along[i]) / (across[j] - across[i]) for i in range(len(p)) for j in range(i + 1, len(p)) if across[j] - across[i] > 1.5]
    skew = float(np.median(pairs)) if pairs else 0.
    start = middle_of(along - skew * across, w)
    length = middle_of(np.array([b.length for b in group]), w * np.array([b.length for b in group]) ** 2)
    width = middle_of(np.array([b.width for b in group]), w)
    gaps = np.diff(across)
    gaps = gaps[gaps > .5]
    pitch = float(np.median(gaps)) if len(gaps) else 1.
    if len(gaps):
      small = gaps[gaps < 1.4 * gaps.min()]
      pitch = float(np.median(small)) if len(small) >= 2 else pitch
    bars, last = [], None
    for b, a in zip(group, across, strict=True):
      if last is not None:
        k = round((a - last) / pitch)
        for j in range(1, min(k, 4)):      # worn off or hidden
          bars.append((f'{group[0].name}+{len(bars)}', last + (a - last) * j / k, b))
      if last is None or a - last > .5 * pitch:
        bars.append((b.name, a, b))
        last = a
    hits = max(b.hits for b in group)
    tones = {c: sum(k for b, k in zip(group, w, strict=True) if b.color == c) for c in COLORS}
    color = max(tones, key=tones.get)
    trust = float(np.median([b.trust for b in group]))
    sure = trust > 1e-4 and pitch > width + .2 and (hits >= 3 or len(group) > 4 and np.mean([b.hits for b in group]) >= 1.5)
    # the ends of dashed lines beside each other, posts and cars make a row of bars as well, but none that is so even
    steps, there = in_step(across)
    wide, long, often = (float(np.median([b.width for b in group])), float(np.median([b.length for b in group])), float(np.mean([b.hits for b in group])))
    even = steps >= 5 and there >= .75 and wide >= .36 or steps == 4 and there == 1 and long >= 1.8 and (wide >= .42 or often >= 2.5 and pitch >= .9)
    return dict(head=head, length=length, sure=sure, even=sure and even,
                bars=[(name, o + n * a + u * (start + skew * a), length, width, color) for name, a, _ in bars])

  def stops(self):
    """stop lines; pieces in one row are one line"""
    left, out = sorted((b for b in self.things if b.kind == STOP), key=lambda b: -b.trust * b.length), []
    while left:
      a = left.pop(0)
      p, length, hits = a.p, a.length, a.hits
      u = np.array([math.cos(a.heading), math.sin(a.heading)])
      again = True
      while again:
        again = False
        for b in left:
          d = b.p - p
          near = abs(d @ (-u[1], u[0])) < .7 and abs(d @ u) - (length + b.length) / 2 < 1.
          if near and abs(turned(a.heading, b.heading)) < .2:
            ends = [-length / 2, length / 2, d @ u - b.length / 2, d @ u + b.length / 2]
            p, length, hits = p + u * (min(ends) + max(ends)) / 2, max(ends) - min(ends), max(hits, b.hits)
            left.remove(b)
            again = True
            break
      if length > 2.2 and hits >= 3:
        out.append((a.name, p, a.heading, length, min(max(a.width, .3), .6), a.color))
    return out

  def message(self):
    """the drawing as plain values, as of the last move()"""
    told = self.calm(dict(self.tidy.tell(self)), self, tidy.ALONG)
    guides, (left, right) = self.colors.tell(self.time or 0., told['laneWidth'])
    count, index = (self.road.count, self.road.index) if len(self.lines) == 4 and self.counted() else (0, 0)
    return dict(told, laneCount=count, laneIndex=index, speed=self.speed * self.scale, yawRate=self.turn,
                guides=guides, leftPosts=left, rightPosts=right)

  def twins(self, picture, uv_offset):
    """One yellow line of the road a look: is it two? From farther off than close_up(), also those of the lanes beyond, and where one of the two is worn"""
    lines = self.tidy.lines
    for line in lines.values():
      line.rolled += self.tidy.driven
    todo = [k for k, line in sorted(lines.items()) if 'yellow' in (line.look[1], (line.other or line.look)[1]) and line.alpha > .3]
    if not todo or self.light < 25 or self.tidy.middle is None:
      return
    self.turned += 1
    k = min(todo, key=lambda k: lines[k].tried)     # one that is new
    if lines[k].tried > 2:                          # or, every other time, one that did not look as it is told
      odd = [k for k in todo if lines[k].odd] if self.turned % 2 else []
      k = (odd or todo)[self.turned // 2 % len(odd or todo)]
    if lines[k].pairs and lines[k].rolled < .5:     # the same view again tells nothing new
      return
    way = self.tidy.middle + self.tidy.side(k) + lines[k].aside(tidy.ALONG)
    line, two = lines[k], self.pair(tidy.ALONG, way, picture, uv_offset)
    line.tried += 1
    if two is not None:
      line.rolled = 0.
      # one of the two may be worn, and from far to the side they run into one: that they are two says more than that they are not
      far = abs(float(np.interp(12., tidy.ALONG, way))) > 3
      line.twin = min(max(line.twin + (2.5 if two else -.7 if far else -1.), -1.), 4.)
      line.pairs, line.odd = line.pairs + 1, bool(two) != (line.look[0] == 'doubleSolid')

  def pair(self, x, y, picture, uv_offset):
    """whether there is another yellow line close beside the yellow one there: None if there is none at all"""
    side = abs(float(np.interp(12., x, y)))
    near = max(8.2, 1.9 * side)
    ahead, across = np.arange(near, near + 10, .25), np.arange(-1.3, 1.31, .02)
    way = np.interp(ahead, x, y)
    slope = np.gradient(way, .25)
    m, px, py = self.view, ahead[:, None] - slope[:, None] * across, way[:, None] + across
    u, v, w = (m[i, 0] * px + m[i, 1] * py + m[i, 3] for i in range(3))
    u, v = (u / w).astype(int), (v / w).astype(int)
    good = ((u > 2) & (u < self.limits[0] - 3) & (v > 2) & (v < self.limits[1])).all(1)
    if good.sum() < 12:
      return None
    u, v = u[good], v[good]
    light = picture[v * self.stride + u].astype(np.float32) - 16
    at = uv_offset + v // 2 * self.uv_stride + u // 2 * 2
    hue = picture[at + 1].astype(np.float32) - picture[at]
    light, hue = light - np.median(light, 1)[:, None], hue - np.median(hue, 1)[:, None]
    paint = np.clip(light + 2 * np.maximum(hue, 0), 0, None) / (self.light + 7)
    paint[:, 1:-1] = (paint[:, :-2] + paint[:, 1:-1] + paint[:, 2:]) / 3
    rows = np.flatnonzero(paint.max(1) > .15)
    if len(rows) < 10:
      return None
    n = len(across)
    wide = np.pad(np.clip(paint[rows], 0, 1), ((0, 0), (15, 15)))
    windows = np.lib.stride_tricks.sliding_window_view(wide, n, 1)
    heavy = (np.clip(paint[rows], 0, 1) * np.arange(n)).sum(1) / np.maximum(np.clip(paint[rows], 0, 1).sum(1), 1e-3)
    shift = np.clip(np.round(heavy - np.median(heavy)).astype(int), -15, 15) + 15
    for _ in range(3):
      mean = windows[np.arange(len(rows)), shift].mean(0)
      shift = (windows @ (mean - mean.mean())).argmax(1)
    pick = np.clip(np.arange(n)[None] + shift[:, None] - 15, 0, n - 1)
    mean = np.median(windows[np.arange(len(rows)), shift], 0)
    tint, white = (np.median(np.take_along_axis(v[rows], pick, 1), 0) for v in (hue, light))
    yellow = np.convolve(np.pad(tint / (np.maximum(white, 0) + 8), 1, mode='edge'), np.ones(3) / 3, 'valid') - min(self.pale, 0.)
    main = int(np.argmax(mean * (yellow > .15)))
    if mean[main] < .12 or yellow[main] < .15:
      return None
    for sign in (-1, 1):
      k = [k for k in main + sign * np.arange(9, 30) if 4 <= k < n - 4]      # its middle 18 to 58 cm away
      k = [k for k in k if mean[k] > max(.2 * mean[main], .07) and mean[k] >= .98 * mean[k - 4:k + 5].max()]
      if not k:
        continue
      other = max(k, key=lambda k: mean[k])
      between, beyond = mean[min(main, other):max(main, other) + 1].min(), mean[np.clip(other + sign * np.arange(6, 14), 0, n - 1)].min()
      # a line, not a curb, which is wide, and not the pale gutter beside a yellow line, which has some of its color
      if yellow[other] > max(.12, .6 * yellow[main]) and between < (.88 if side > 3 else .75) * mean[other] and beyond < .55 * mean[other]:
        return 1.
    return 0.

  def along(self, x, y, picture):
    """The line there, 14 m of it, row by row. (black, side, painted, off): black: white dashes and black ones in turn, as on concrete, which
    makes no solid line of it. side: beside a solid line a broken one, 1 to the left of it, -1 to the right, 0 none; so much of that is
    painted, and so far off it is. None: too little is seen. close_up() goes by what most of the rows have, and dashes are in fewer."""
    ahead, across = np.arange(8.2, 22.2, .25), np.arange(-1., 1.01, .02)
    way = np.interp(ahead, x, y)
    slope = np.gradient(way, .25)
    m, px, py = self.view, ahead[:, None] - slope[:, None] * across, way[:, None] + across
    u, v, w = (m[i, 0] * px + m[i, 1] * py + m[i, 3] for i in range(3))
    u, v = (u / w).astype(int), (v / w).astype(int)
    good = ((u > 2) & (u < self.limits[0] - 3) & (v > 2) & (v < self.limits[1])).all(1)
    if good.sum() < 30:
      return None
    light = picture[v[good] * self.stride + u[good]].astype(np.float32) - 16
    light = np.clip((light - np.median(light, 1)[:, None]) / (self.light + 7), -1, 1)
    light[:, 1:-1] = (light[:, :-2] + light[:, 1:-1] + light[:, 2:]) / 3
    rows, n = np.arange(len(light)), len(across)

    def fitted(of, far):              # each row moved by up to 20 cm, so that what the rows have in common is one straight line
      windows, shift = np.lib.stride_tricks.sliding_window_view(np.pad(of, ((0, 0), (10, 10))), n, 1), np.full(len(rows), 10)
      for _ in range(4):
        mean = windows[rows, shift].mean(0)
        mean[:n // 2 - far] = mean[n // 2 + far + 1:] = 0
        main = int(mean.argmax())
        box = slice(max(main - 8, 0), main + 9)
        shift = (windows[:, :, box] @ (mean[box] - mean[box].mean())).argmax(1)
      return np.lib.stride_tricks.sliding_window_view(np.pad(light, ((0, 0), (10, 10))), n, 1)[rows, shift], main

    def dashes(fit, k, level):        # where there is some of it: from row to row
      on = closed(closed(fit[:, k - 2:k + 3].mean(1) > level, 3, True), 3, False)
      return on, np.flatnonzero(np.diff(np.concatenate([[0], on.astype(int), [0]]))).reshape(-1, 2)

    def narrow(profile, k, level):
      a = b = k
      while a > 0 and profile[a - 1] > level:
        a -= 1
      while b < n - 1 and profile[b + 1] > level:
        b += 1
      return 2 < b - a < 20

    fit, main = fitted(np.abs(light), 15)
    dark = -np.percentile(fit, 25, axis=0)
    k = max(range(max(main - 8, 3), min(main + 9, n - 3)), key=lambda k: dark[k])
    if dark[k] > .12 and narrow(dark, k, .5 * dark[k]):
      on, ends = dashes(-fit, k, .5 * dark[k])
      ground = fit[:, [q for q in (*range(k - 17, k - 9), *range(k + 10, k + 18)) if 0 <= q < n]].mean(1)
      white = fit[:, max(k - 6, 0):k + 7].max(1) > ground + .1                # what is not black is white, not the bare road
      if .15 < on.mean() < .85 and np.diff(ends, axis=1).max() >= 5 and len(ends) <= 3 and white[~on].mean() > .6:
        return True, 0, 0., 0.
    fit, main = fitted(np.maximum(light, 0), 32)
    usual = np.median(fit, 0)
    main = max(range(max(main - 3, 3), min(main + 4, n - 3)), key=lambda k: usual[k])
    top = float(usual[main])
    if top < .12 or not narrow(usual, main, .5 * top) or dashes(fit, main, .4 * top)[0].mean() < .85:
      return False, 0, 0., 0.
    high, best = np.percentile(fit, 80, axis=0), (0, 0., 0.)
    for sign in (-1, 1):
      band = [k for k in main + sign * np.arange(8, 38) if 5 <= k < n - 5 and high[k] > max(.4 * top, .1) and high[k] >= .98 * high[k - 5:k + 6].max()]
      if not band:
        continue
      k = max(band, key=lambda k: high[k])
      between, beyond = high[min(main, k):max(main, k) + 1].min(), high[np.clip(k + sign * np.arange(10, 16), 0, n - 1)].max()
      if max(between, beyond) > .6 * high[k] or not narrow(high, k, .6 * high[k]):      # the edge of something, or all of it bright
        continue
      on, ends = dashes(fit, k, .5 * high[k])
      if len(ends) and .1 < on.mean() < .8 and np.diff(ends, axis=1).max() >= 4 and len(ends) <= 4 and on.mean() > best[1]:
        best = sign, float(on.mean()), float(across[k] - across[main])
    return False, *best

  def lane(self, line):
    """what kind of line it is, and its color"""
    if line.on is None or line.full is None or line.age < 4 or line.full < .10 and not line.dashes.sure(self.gone):
      return None
    now = self.time or 0.
    color = line.shown.get('color', 'white')
    color = line.hold('color', COLORS[1 + int(line.color.argmax())] if line.color.max() > (.45 if color == 'white' else .3) else 'white', now,
                      HOLD if line.color.max() > .15 else WHITE)
    was = line.shown.get('style')
    solid = line.full > (.7 if was is None else .78 if was == 'dashed' else .62)      # dashes smear into .6 and more at speed
    solid |= line.double > .7 and line.close > 2 and line.sides.max() > .7     # from afar the two of a double line hide each other
    if line.black > (.3 if was == 'dashed' else .6):
      solid = False
    style = 'solid' if solid else 'dashed'
    if color == 'white' and line.mate > (1. if was in PAIRS else 2.4):
      style = 'dashedSolid' if line.met[0] > 0 else 'solidDashed'
    elif solid and line.double > (.6 if was == 'solid' else .4 if was in PAIRS else .5):
      style = 'solidDashed' if line.sides[1] < .7 < line.sides[0] else 'dashedSolid' if line.sides[0] < .7 < line.sides[1] else 'doubleSolid'
    return line.hold('style', style, now, WHITE if line.turning(now) else HOLD), color

  def turning(self, k):
    """whether our own line (0: the left one) has just turned from a yellow one into a white one"""
    return self.lines[1 + k].turning(self.time or 0.)

  def doubted(self, k):
    """whether our own line (0: the left one) may be another one than the white one that it is told to be"""
    line, sides = self.lines[1 + k], self.road.sides
    return bool(line.unread or line.color.max() > TINGED or abs(self.gone - min(line.near, line.read)) > UNSEEN or self.golden(k) or sides.tinged(k) or
                (sides.line(k) or LOOKS[0])[1] != 'white')

  def golden(self, k):
    """whether there is yellow paint on the map where our own line is, however sure the model is of that line"""
    return self.road.here is not None and any(yellow and abs(d - self.road.here[1 + k]) < .45 for d, _, yellow in self.road.found)

  def counted(self):
    """whether the number of lanes is good enough to go by, not only to be drawn"""
    sides = self.road.sides
    return not sides.dim and not any(sides.told[n] and (line.unread or n in self.tidy.gilt or self.golden(n)) or sides.doubtful(n, line.color[0])
                                     for n, line in enumerate(self.lines[1:3]))

  def sure(self, line, style):
    """whether it is what it looks like. In the dark pieces of a solid line show between snow and slush, and streaks side by side"""
    return style in ('solid', 'doubleSolid') or self.light >= colors.DAY or style == 'dashed' and line.dashes.sure(self.gone)


def in_step(across):
  """how many of the bars, in one row with at most one gap at a time, stand at even steps, and how much of that row is there"""
  off = (across[None, None] - across[None, :, None]) / PITCH[:, None, None]
  step = np.round(off)
  on = np.abs(off - step) * PITCH[:, None, None] < .13
  best = 0, 0.
  for p, o in zip(*np.unravel_index(np.argsort(-on.sum(-1), axis=None, kind='stable')[:12], on.shape[:2]), strict=True):
    at = np.unique(step[p, o][on[p, o]])
    row = max(np.split(at, np.flatnonzero(np.diff(at) > 2) + 1), key=len)
    best = max(best, (len(row), len(row) / (row[-1] - row[0] + 1)), key=lambda v: v[0] * v[1])
  return best


def middle_of(v, w):
  """weighted median"""
  o = np.argsort(v)
  c = np.cumsum(w[o])
  return float(v[o][min(np.searchsorted(c, c[-1] / 2), len(v) - 1)])


def closed(on, r, fill):
  """fill: gaps up to r samples closed; else: runs up to r samples dropped"""
  a = on if fill else ~on
  edge = np.flatnonzero(np.diff(np.concatenate([[True], a, [True]]).astype(int)))
  a = a.copy()
  for b, c in edge.reshape(-1, 2):
    if c - b <= r and b > 0 and c < len(a):
      a[b:c] = True
  return a if fill else ~a
