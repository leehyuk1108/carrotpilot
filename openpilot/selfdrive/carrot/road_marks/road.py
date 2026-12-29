"""How many lanes the road has in the car's direction, which one the car is in, and where the lines beyond the four of the
model run: the picture is combed for paint along the car's way, side by side, and what is found is put together from the
own lane outwards. What is not clear stays 0 (not sure)."""
import ctypes
import math

import numpy as np

from openpilot.selfdrive.carrot.road_marks.colors import MIDST

REACH, STEP = 19., .1
AT = np.arange(-REACH, REACH + .01, STEP).astype(np.float32)       # metres to the left of the way
AHEAD = 1 / np.linspace(1 / 11, 1 / 62, 46)      # m, where the picture is combed
YELLOW = .14
# a colored band that leads to an exit is as bright as a line, but none: m to either side of its middle, up to where ahead that goes with it, how
# fast it is known and forgotten again, and how sure it has to be
BAND, WITH, KNOWN = .45, 30., (.5, .07, .4)
floats = np.ctypeslib.ndpointer(np.float32, flags='C')


def bind(lib):
  pointer, number, value = ctypes.c_void_p, ctypes.c_int, ctypes.c_float
  lib.rm_comb.restype = None
  lib.rm_comb.argtypes = [pointer, pointer, number, number, number, number, floats, number, floats, number, value, value, floats]


class Road:
  def __init__(self, lib):
    self.lib, self.day = lib, True                # day: neither the dark nor lamps color white paint
    self.reset()

  def reset(self):
    self.paint, self.tint, self.known, self.band, self.before = *(np.zeros(len(AT)) for _ in range(4)), None
    self.here = None                              # where the model's four lines are beside the car, once it was sure of one
    self.outer, self.shown, self.votes = [], {}, (np.zeros(8), np.zeros(8))      # lines beyond the model's; lanes to the left and to the right of ours
    self.count = self.index = 0
    self.still, self.white, self.found, self.hues = 0., True, [], []
    self.pale = 0.                                # how yellow white paint looks: below 0 where the sky alone lights the road
    self.beside = [False, False]                  # whether the line to the left of us, and that to the right, was yellow
    self.least = np.zeros((2, 8))                 # for how many metres so many lanes at least were seen on that side, the last one's end was not

  def see(self, picture, uv_offset, stride, uv_stride, view, limits, x, lines, probs, edges, stds, light, gray, own_lines, posts, way, turn, going=None,
          bands=()):
    """view: 3 x 4, from the road (x ahead, y left, z up) to pixels; way, turn: metres driven and radians turned since the last look; going: while
    it may be changing lanes, m to the left that the road went beside the car since then, and its way at AHEAD from there (y left); bands: Colors.bands"""
    # the way: the shape of the lines the model is sure of
    w = np.array(probs) ** 2
    if w.max() < .15 and going is None:
      self.reset()
      return
    here, ahead = np.array([np.interp(0., x, y) for y in lines]), AHEAD
    shape = going[1] if going else sum(k * (np.interp(ahead, x, y) - h) for k, y, h in zip(w, lines, here, strict=True)) / w.sum()
    slope = np.gradient(shape, ahead)
    n = 1 / np.sqrt(1 + slope * slope)
    near, far = np.stack([ahead, shape, 0 * ahead, 0 * ahead + 1]), np.stack([ahead - slope * n, shape + n, 0 * ahead, 0 * ahead + 1])
    a, b = view @ near, view @ far
    a, b = a[:2] / a[2], b[:2] / b[2]
    rows = np.column_stack([a[0], a[1], b[0] - a[0], b[1] - a[1], np.abs(b[0] - a[0])]).astype(np.float32)
    out = np.empty((len(AT), 3), np.float32)
    at = picture.ctypes.data
    self.lib.rm_comb(at, at + uv_offset, limits[0], int(limits[1]), stride, uv_stride, rows, len(rows), AT, len(AT), float(light), float(gray), out)
    # what was seen before, moved with the car
    if going:
      self.move(going[0])
    elif self.before is not None:
      moves = [h - g for h, p in zip(here, probs, strict=True) if p > .4 for g, q in self.before if q > .4 and abs(h - g) < .8]
      if moves:
        self.move(float(np.median(moves)))
    self.before = [(h, p) for h, p in zip(here, probs, strict=True)]
    f = np.where(out[:, 1] > 6, .14, 0.)
    self.paint += f * (out[:, 0] / np.maximum(out[:, 1], 1) - self.paint)
    self.tint += f * (out[:, 2] / np.maximum(out[:, 1], 1) - self.tint)
    self.known += f * (1 - self.known)
    self.shape, self.ahead, self.here, self.light = shape, ahead, here, light
    there = np.zeros(len(AT), bool)
    for y, lean in bands:
      a, b = sorted((y - float(np.interp(MIDST, ahead, shape)), y + lean * (WITH - MIDST) - float(np.interp(WITH, ahead, shape))))
      there |= (AT > a - BAND) & (AT < b + BAND)
    self.band += np.where(there, KNOWN[0] * (1 - self.band), -KNOWN[1] * self.band)
    self.count_lanes(x, probs, [float(np.interp(12., x, e) - np.interp(12., ahead, shape)) for e in edges], stds, own_lines, posts, light, way, turn)
    self.show(probs, way)

  def move(self, by):
    self.paint, self.tint, self.known, self.band = (np.interp(AT - by, AT, v) for v in (self.paint, self.tint, self.known, self.band))

  def changed(self, n):
    """the car is n lanes further to the left: the same road, another place in it"""
    if not n:
      return
    for side, v in enumerate(self.votes):
      k = -n if side == 0 else n
      v[:] = np.roll(v, k)
      v[slice(0, k) if k > 0 else slice(k, None)] = 0
    self.least[:] = 0
    if self.count:
      self.index -= n
      if not 0 < self.index <= self.count:
        self.count = self.index = 0

  def forget(self, line):
    """another line is where that one of the model's four was: its color is to be seen anew"""
    if self.here is not None:
      self.tint[np.abs(AT - self.here[line]) < .8] *= .2

  def beyond(self):
    """a crossing is behind us: how many lanes there are, and what is painted beside the next ones, is to be seen anew"""
    if self.here is not None:                     # (nothing of the road is known yet)
      others = (AT > self.here[1] + .8) | (AT < self.here[2] - .8)
      for v in (self.paint, self.tint, self.known):
        v[others] *= .2
    self.outer, self.shown, self.count, self.index = [], {}, 0, 0
    for v in (*self.votes, self.least):
      v *= .1

  def passed(self, side, n):
    """a lane has begun or ended beside the car: there are n on that side now"""
    votes, least = self.votes[side], self.least[side]
    if not self.count or n >= len(votes):
      return
    self.count += n - (self.index - 1 if side == 0 else self.count - self.index)
    self.index = n + 1 if side == 0 else self.index
    votes *= .2
    votes[n] = max(votes[n], 20., 4 * votes.sum())
    least[1:n + 1], least[n + 1:] = np.maximum(least[1:n + 1], 12.), 0.

  def peaks(self):
    """lines across the road: where, how much of it is painted, yellow or not"""
    p = np.convolve(self.paint, (.25, .5, .25), 'same')
    tint = np.convolve(self.tint, (.25, .5, .25), 'same')      # how much more yellow than the ground beside it
    self.hues = []                                # and how yellow, white paint around 0
    around = np.sort([np.roll(p, k) for k in (-10, -8, -6, 6, 8, 10)], 0)[2:4].mean(0)      # the median
    for d in self.here[1:3]:
      k = abs(AT - d) < .35
      if self.day and k.any() and p[k].max() > .08:
        i = np.flatnonzero(k)[p[k].argmax()]
        if tint[i] < .08 * p[i]:
          self.pale += .1 * (max(float(tint[i] / p[i]), -.25) - self.pale)
    out = []
    for i in np.flatnonzero((p[2:-2] >= p[1:-3]) & (p[2:-2] > p[3:-1])) + 2:
      ground = float(around[i])
      if p[i] > .055 and p[i] > 1.7 * ground + .02 and p[max(i - 4, 0):i + 5].max() == p[i] and self.known[i] > .5 and self.band[i] < KNOWN[2]:
        out.append((float(AT[i]), float(p[i]), bool(tint[i] > (YELLOW + min(self.pale, 0.) if self.day else .33) * p[i])))
        self.hues.append((float(AT[i]), float(tint[i] / p[i]) - min(self.pale, 0.)))
    return out

  def count_lanes(self, x, probs, edges, stds, own_lines, posts, light, way, turn):
    """own_lines: for the model's four, the painted share, yellow or not, and whether it may be; posts: x, y (left positive) of posts"""
    lines = self.peaks()
    self.white = self.day or any(v > .1 and not yellow for _, v, yellow in lines)      # under some lamps all paint is yellow
    self.found = lines if self.white else []
    for n in (0, 3):
      if probs[n] > .5 and not any(abs(d - self.here[n]) < .7 for d, _, _ in lines):
        lines.append((self.here[n], None, own_lines[n][1]))
    self.outer = []
    for side, v in enumerate(self.votes):
      yellow = bool(own_lines[1 + side][1])
      if yellow != self.beside[side]:             # another line begins there, and with it another road: a lane more, or one less
        self.beside[side] = yellow
        v *= .25
      v *= math.exp(-way / 45)
    self.still += way + 60 * abs(turn)            # another road after a turn
    if min(probs[1:3]) < .3:
      if self.still > 90:                         # nor is it known any more how many there are
        self.count = self.index = 0
      return
    own = self.here[1], self.here[2]
    wide = min(max(own[0] - own[1], 2.7), 3.8)
    fenced = [y - float(np.interp(px, self.ahead, self.shape)) for px, y in posts if 4 < px < 35]
    for side, sign in ((0, 1), (1, -1)):
      edge, std = sign * edges[side], stds[side]
      if std > 1.4:
        edge = None
      at, count = sign * own[side], 0
      here = next(((v, yellow) for d, v, yellow in lines if abs(sign * d - at) < .5 and v is not None), None)
      share, yellow, may = own_lines[1 + side]
      share = max(share or 0., here[0]) if here else share
      yellow = here[1] and may if here else yellow
      while True:
        solid = share is not None and share > .5
        if sum(abs(sign * f - at) < .8 for f in fenced) >= 2 or yellow and self.white and (solid or not side and self.day):
          sure = True                                   # the center line, or posts nobody drives through
          break
        near = [(sign * d, v, tint) for d, v, tint in lines
                if at + .78 * wide < sign * d < at + 1.32 * wide and (edge is None or sign * d < edge + .4 + .4 * std)]
        if near:
          d, v, yellow = max(near, key=lambda q: (q[1] or .1) - .05 * abs(q[0] - at - wide))
          count, at, share = count + 1, d, v
          self.outer.append((side, count, sign * d, yellow, share))
          continue
        room = None if edge is None else edge - at
        if room is not None and room < .72 * wide and std < 1.:
          sure = True                                   # curb or shoulder
        elif room is not None and share is not None and not solid and room < 1.6 * wide:
          count, sure = count + 1, True                 # there is a lane on the other side of a broken line
        else:
          sure = False
        break
      if sure and count < 8:
        self.votes[side][count] += min(way, 4.)
      self.least[side] *= math.exp(-way / 45)
      if count:                                       # over a broken white line, up to another line: a lane, whatever is behind it
        self.least[side][1:count + 1] += min(way, 4.)
      if sure:
        self.least[side][count + 1:] *= math.exp(-way / 8)
    best = []
    for v in self.votes:
      k = int(v.argmax())
      best.append(k if v[k] > (10 if light > 25 else 16) and v[k] > (.65 if light > 25 else .75) * v.sum() else None)
    was = (self.index - 1, self.count - self.index) if self.count else (8, 8)         # a lane that has begun there, where it was known before
    for side, (v, least) in enumerate(zip(self.votes, self.least, strict=True)):
      share, yellow, _ = own_lines[1 + side]
      more = int((least > 10).sum())
      if light > 25 and more > was[side] and not yellow and share is not None and share < .5 and least[more] > v[:more].sum() and v[more:].sum() < 10:
        best[side] = more
    if any(k is None and v.sum() > 10 for k, v in zip(best, self.votes, strict=True)):
      self.still += 2 * way                         # what is seen now says something else, only not what yet
    if None not in best:
      self.count, self.index, self.still = best[0] + 1 + best[1], best[0] + 1, 0.
    elif self.still > 90:
      self.count = self.index = 0

  def show(self, probs, way):
    """the lines beyond the model's four, one place each: side and how many lanes away"""
    now = {(side, n): (d, yellow, share) for side, n, d, yellow, share in self.outer if n > 1 or probs[3 * side] < .4}
    for key in {*now, *self.shown}:
      new, old = now.get(key), self.shown.get(key)
      if new and (old is None or abs(new[0] - old[0]) > 1.):
        old = self.shown[key] = [new[0], float(new[1]), new[2] or 0., 0.]
      if new:
        for k, f in ((0, .3), (1, .2), (2, .2)):
          old[k] += f * (float(new[k] or 0.) - old[k])
      old[3] += (1 - math.exp(-way / 12)) * (bool(new) - old[3])
      if not new and old[3] < .1:
        del self.shown[key]
