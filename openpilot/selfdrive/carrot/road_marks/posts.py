"""Posts that stand on the road: orange lane delineators with white bands, white or grey bollards.

core.cc finds narrow upright things in one picture as if they stood on the road; here they are followed while the car drives.
Only what stays at one place of the world is a post: a rail or a sign behind the curb is not where its foot seems to be.
"""
import ctypes
import math

import numpy as np

STEPS, STEP = 11, .13               # as in rm_posts: one step under the foot, ten above it
FAR, SIDE = 34., 9.
APART = 1.1                         # nobody plants them closer
NEARER = 2.                         # m
floats = np.ctypeslib.ndpointer(np.float32, flags='C')


def bind(lib):
  pointer, number = ctypes.c_void_p, ctypes.c_int
  lib.rm_posts.restype, lib.rm_posts.argtypes = number, [pointer, pointer, number, number, number, number, floats, number, floats, number]


class Post:
  __slots__ = ('name', 'p', 'trust', 'high', 'red', 'hits', 'miss', 'first', 'last', 'alpha')

  def __init__(self, name, p, trust, high, red, far):
    self.name, self.p, self.trust, self.high, self.red = name, p, trust, high, red
    self.hits, self.miss, self.first, self.last, self.alpha = 1, 0, far, far, 0.

  @property
  def sure(self):
    # a white one has to stay where it is while we come nearer: until then it may be the edge of a car, or a bar of a crosswalk
    return self.red > .3 and (self.hits >= 2 or self.last < 14) or self.hits >= 3 and self.first - self.last > NEARER


class Posts:
  def __init__(self, lib):
    self.lib, self.posts, self.names, self.table = lib, [], 0, None
    self.out = np.empty((300, 5), np.float32)

  def place(self, view, width, height):
    """view: 3 x 4, from the road (x ahead, y left, z up) to pixels"""
    def at(x, y, z):
      q = np.tensordot(view, np.stack(np.broadcast_arrays(x, y, z, 1.)), 1)
      return q[:2] / q[2]
    x = np.geomspace(FAR, 4.6, 2000)
    v = at(x, 0., 0.)[1] / 2
    rows, last = [], 99.
    for a, b in zip(v, x, strict=True):         # a row of the half picture each, near the car not that many
      if a < .79 * height / 2 and (not rows or a >= rows[-1][0] + 1 and last - b >= .1):
        rows.append((a, b))
        last = b
    x = np.array([b for _, b in rows])
    self.up = view[1, 3] / view[2, 2] if view[2, 2] else 1.3
    e = at(x[:, None], 0., np.arange(STEPS + 1)[None] * STEP - STEP)
    size = (at(x, -.5, 0.)[0] - at(x, .5, 0.)[0]) / 2
    ends = np.sort([at(x, SIDE, 0.)[0] / 2, at(x, -SIDE, 0.)[0] / 2], 0)
    middle = at(x, 0., 0.)[0] / 2
    self.table = np.column_stack([e[1] / 2, (e[0, :, -1] - e[0, :, 1]) / 2 / (STEPS - 1), size, ends[0], ends[1], x]).astype(np.float32)
    self.middle, self.size, self.x = middle, size, x
    self.shape = width, height

  def see(self, picture, uv_offset, stride, uv_stride, marks, x, lines, probs, edges, stds, cars):
    at = picture.ctypes.data
    count = self.lib.rm_posts(at, at + uv_offset, *self.shape, stride, uv_stride, self.table, len(self.table), self.out, len(self.out))
    self.follow(self.one_each(self.out[:count], x, lines, probs, edges, stds, cars), marks)

  def follow(self, found, marks):
    ahead = marks.ahead(np.array([b.p for b in self.posts])) if self.posts else np.empty((0, 2))
    pairs, orange = [], np.array([b.red > .3 for b in self.posts])
    for n, (fx, fy, *_) in enumerate(found):
      d = ahead - (fx, fy)
      gate = np.minimum(np.where(orange, .6, .3) + .0025 * fx * fx, 1.3)
      # orange ones stand in a row along the road: which of them it is tells how far off it is, not so well how far aside
      aside = np.where(orange, .4 + .035 * fx, .25 + .012 * fx)
      ok = np.flatnonzero((np.abs(d[:, 0]) < gate) & (np.abs(d[:, 1]) < aside))
      pairs += [(abs(d[k, 0]) / gate[k] + (.7 if orange[k] else 2) * abs(d[k, 1]), n, k) for k in ok]
    used, met = set(), set()
    for _, n, k in sorted(pairs):
      if n in used or k in met:
        continue
      used.add(n)
      met.add(k)
      b, (fx, fy, clear, high, red) = self.posts[k], found[n]
      trust = 1 / fx ** 4
      f = trust / (trust + b.trust)
      b.p = b.p + f * (marks.world(fx, fy) - b.p)
      b.high, b.red = b.high + f * (high - b.high), b.red + f * (red - b.red)
      b.trust, b.hits, b.miss, b.last = b.trust * .7 + trust, b.hits + 1, 0, fx
    for n, (fx, fy, clear, high, red) in enumerate(found):
      if n not in used and fx < .85 * FAR:
        self.names += 1
        self.posts.append(Post(self.names, marks.world(fx, fy), 1 / fx ** 4, high, red, fx))
    seen = range(len(ahead))
    for k in seen:
      if k not in met and 7 < ahead[k, 0] < 18 and self.in_view(*ahead[k]):
        self.posts[k].miss += 1
    ahead = marks.ahead(np.array([b.p for b in self.posts])) if self.posts else np.empty((0, 2))
    self.posts = [b for b, (ax, ay) in zip(self.posts, ahead, strict=True) if ax > -25 and b.miss < (2 if b.hits < 4 else 3) and math.hypot(ax, ay) < 80]
    self.once(marks)
    for b in self.posts:
      b.alpha = min(b.alpha + .25, 1.) if b.sure else 0.

  def once(self, marks):
    """of a post kept twice the one seen last stays, then the one seen from closer"""
    if len(self.posts) < 2:
      return
    p, rank = marks.ahead(np.array([b.p for b in self.posts])), np.array([b.miss * -1e3 + b.trust * 1e4 + b.hits for b in self.posts])
    d = np.abs(p[None] - p[:, None])
    orange = np.array([b.red > .3 for b in self.posts])
    worse = ((d[..., 0] < APART) & (d[..., 1] < np.where(orange & orange[:, None], 1.2, .7)) & (rank > rank[:, None])).any(1)
    self.posts = [b for b, w in zip(self.posts, worse, strict=True) if not w]

  def in_view(self, x, y):
    k = int(np.abs(self.x - x).argmin())
    u = 2 * (self.middle[k] - y * self.size[k])
    return 30 < u < self.shape[0] - 30

  def one_each(self, raw, x, lines, probs, edges, stds, cars):
    """x, y, how clear, height, share of red: one per post"""
    if not len(raw):
      return np.empty((0, 5))
    k = raw[:, 1].astype(int)
    fx, fy = self.x[k], (self.middle[k] - raw[:, 0]) / self.size[k]
    left, right = (np.interp(fx, x, lines[n]) for n in (1, 2))
    own = (fy < left - .4) & (fy > right + .4) if min(probs[1:3]) > .4 else np.abs(fy) < 1.2      # what we drive over is painted
    keep = ~own
    for cx, cy in cars:
      keep &= ~((fx > cx - 2) & (np.abs(fy - cy) < 1.4))
    # white ones stand along the road, what is further out belongs to a fence
    out_l, out_r = fy - np.interp(fx, x, edges[0]), np.interp(fx, x, edges[1]) - fy
    beyond = np.where(fy > 0, out_l, out_r) > .85
    unsure = np.where(fy > 0, stds[0], stds[1]) > .9
    keep &= (raw[:, 4] > .25) | ~beyond & (~unsure | (raw[:, 2] > .6))
    fx, fy, raw = fx[keep], fy[keep], raw[keep]
    out = []
    left = list(np.argsort(-raw[:, 3] * raw[:, 2]))
    while left:
      n = left[0]
      same = [m for m in left if abs(fy[m] - fy[n]) < .3 + .01 * fx[n] and abs(fx[m] - fx[n]) < .4 + .1 * fx[n]]
      w = raw[same, 3]
      foot = float((fx[same] * w).sum() / w.sum())
      out.append((foot, float((fy[same] * w).sum() / w.sum()), float(raw[n, 3]), float(raw[n, 2]) * STEP, float(raw[same, 4].mean())))
      left = [m for m in left if m not in same]
    return np.array(out).reshape(-1, 5)
