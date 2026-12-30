"""Where paint runs along beside the car, far ahead: the picture is combed for it along the car's way, side by side. And how many lanes the road
has in the car's direction and which one the car is in (beside.py). What is not clear stays 0 (not sure)."""
import ctypes

import numpy as np

from openpilot.selfdrive.carrot.road_marks.beside import Sides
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
    self.sides = Sides()                          # the lanes to the left and to the right of ours
    self.white, self.found, self.hues = True, [], []
    self.pale = 0.                                # how yellow white paint looks: below 0 where the sky alone lights the road

  @property
  def index(self):
    """which lane we are in, from the left"""
    return self.sides.told[0] + 1 if all(self.sides.sure) else 0

  @property
  def count(self):
    return sum(self.sides.told) + 1 if all(self.sides.sure) else 0

  def see(self, picture, uv_offset, stride, uv_stride, view, limits, x, lines, probs, light, gray, going=None, bands=()):
    """view: 3 x 4, from the road (x ahead, y left, z up) to pixels; going: while it may be changing lanes, m to the left that the road went beside
    the car since the last look, and its way at AHEAD from there (y left); bands: Colors.bands"""
    # the way: the shape of the lines the model is sure of
    w = np.array(probs) ** 2
    if w.max() < .15 and going is None:
      sides = self.sides                          # that there are no lines for a while does not make the road another one
      self.reset()
      self.sides = sides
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
    lines = self.peaks()
    self.white = self.day or any(v > .1 and not yellow for _, v, yellow in lines)      # under some lamps all paint is yellow
    self.found = lines if self.white else []

  def move(self, by):
    self.paint, self.tint, self.known, self.band = (np.interp(AT - by, AT, v) for v in (self.paint, self.tint, self.known, self.band))

  def changed(self, n):
    """the car is n lanes further to the left: the same road, another place in it"""
    if not n:
      return
    self.sides.changed(n)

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
    self.sides.beyond()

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
