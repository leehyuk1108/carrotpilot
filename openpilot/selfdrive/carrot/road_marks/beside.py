"""How many lanes there are to the left and to the right of ours, each side for itself, by the map of the paint.

The map is laid out straight along the road and streaks are looked for that go along with it. From our own line outwards one is taken for each lane
that may be there. What kind of streak it is tells which line it can be: those between lanes are broken, white and stand out from the road, the last
one is solid, yellow, worn or not there at all, and beyond it there is at most what shines on the ground. All of them together say how likely it is
that there are so many lanes, and what is seen over some way is added up."""
import math

import numpy as np

from openpilot.selfdrive.carrot.road_marks.colors import gilded

STEP, WIDE = .5, .1                   # m, along and across
BACK, FRONT, BLOCK = -12., 26., 4     # so far along; so many rows of the map are taken together
REACH = 19.                           # m to either side
ROWS = np.arange(BACK, FRONT, STEP) + STEP / 2
AT = ROWS.reshape(-1, BLOCK).mean(1)
OUT = np.arange(-REACH, REACH + WIDE / 2, WIDE)
MIDST = float(AT.mean())
LEANS = np.arange(-.07, .071, .01)    # m a metre that a streak may lead away from the road
PLACES = np.meshgrid(ROWS, OUT, indexing='ij')
SIDES = (0, 1), (1, -1)               # left, right: which way that is
TOP = 6                               # so many lanes at most, less one
CLEAR, FULL, LEAST = .13, .3, .065    # paint: of a streak, at least; as much as there can be; and less than that is not looked at
APART, PAIR = .75, .25                # m from one streak to the next; a line has two stripes
SIGHT = 5., 34.                       # m ahead, where the picture tells the color of it
TO, FROM = (-2, -1, 0, 1, 2), (-8, -7, 7, 8)        # steps of OUT from the middle of a streak: paint, and the road beside it
PALE, CRISP, STANDS = 1.17, 1.35, .06              # so much brighter than the road is paint, and so much more there than around it
YELLOW, BLUE = (-.11, -.06), .06       # U less V by the brightness, against the road
KINDS, HUES = ('none', 'faint', 'dull dashes', 'dashed', 'dull', 'solid'), ('yellow', 'yellowish', 'white', 'blue')
BROKEN, SOLID, YELLOW_ONE, BLUE_ONE, NOTHING = range(5)       # what a line can be
LOOKS = ('dashed', 'white'), ('solid', 'white'), ('solid', 'yellow'), ('dashed', 'blue')
WHOLE = .8                            # so much of it is painted, and a blue one is solid: they come as both
# how likely each of these looks like that: KINDS, HUES. Counted by hand on the drive of 2026-12-30, as are those below
KIND = np.log([[.04, .09, .09, .72, .02, .04], [.04, .20, .15, .04, .27, .30], [.06, .07, .22, .07, .33, .25], [.10, .25, .35, .05, .20, .05],
               [.80, .13, .05, .007, .01, .003]])
HUE = np.log([[.015, .04, .935, .01], [.015, .04, .935, .01], [.50, .17, .32, .01], [.02, .03, .35, .60], [.05, .05, .89, .01]])
FAINTLY = .7                          # how much the color of a faint one counts
# and how likely there is each of them between two lanes, as the last one, and beyond that: left, right
PRIOR = np.log([[[.84, .08, .004, .07, .006], [.02, .22, .58, .002, .178], [.04, .01, .02, .002, .928]],
                [[.88, .06, .004, .04, .016], [.02, .33, .35, .002, .298], [.01, .01, .02, .002, .958]]])
WORN = np.log([[.74, .08, .004, .06, .116], [.78, .06, .004, .04, .116]])       # our own line between two lanes: we know that it is there
VERGE = (0., 2., 1.), (-.2, .8, .5)   # m from the last line to the edge of the road, left and right, and how much more it may be
NEXT = .78, 1.25                      # lanes from a line to the next one, where that is not seen
WEIGHT, MOST = 10., 6.                # m on which one look counts whole; a line is not surer than that, so that another one can take its place
UNLIKE, FADE, EASE = -5., 30., 12.
MISLED = 4.                           # as unlikely as that the model takes something else for the edge
OPPOSITE = np.log([.30, .15, .05, .01, .49])     # what is beyond a yellow line on the left is of those who come towards us
KNOWN, OTHER, SURE = 1.2, 1.3, 2.2    # how much likelier a number of lanes is than any other: to be known, to take the place of one, to be sure
AGAIN, STILL = .1, .3                 # what is left of it all behind a crossing, and of what others tell
DRIVES, FAR = 2.5, 45.                # m/s; m ahead: others who drive tell whose side of the road it is there
WITH, AGAINST, TOLD, LASTS = .25, .8, 4., 60.      # how much one of them tells in one look, all of them at most, and for how many m
OWN = np.log([[.1, .85, .05], [.08, .87, .05], [.9, .09, .01], [.05, .25, .7], [.2, .75, .05]])      # our own line by its color: yellow, white, blue
SEEN = 3                              # looks at it
BLIND = 90.                           # m without a look at it until nothing is known of it any more
POSTS = 100.                          # so unlikely is a lane beyond them
TINGED = .3                           # our own line may well be yellow or blue: from that on nobody is told to go over it
PALER = -.045                         # U less V: with the low sun a white line is yellow close by, but not from afar
TINTED = -.075, .06                   # and beyond that it is yellow, or blue: of white ones 1 in 100 looks so, of yellow ones 3 in 4 or more
DOUBT = 1.5                           # how much may speak against a lane that is seen to begin or to end
HEARD = 40.                           # m of paint to see behind one that it spoke against, until that is settled
CLEARLY = 2.                          # how much likelier a line is of that kind than any other
# In the dark, that is, from where the road is only so bright on, and altogether below that
DARK = 28., 22.
LEFT = 20.                            # m: what a color told in the dark counts for less and less where it is bright, but no daylight to tell one by
# How each kind of line looks there: our own, the next one, and those beyond. Counted at 178 places of a drive at night (2026-12-30), and a third by day, as
# at dusk and on snow more is to be seen
KIND_DARK = np.log([[[.037, .054, .133, .721, .016, .039], [.021, .106, .112, .038, .196, .528], [.028, .097, .236, .075, .303, .261],
                     [.1, .25, .35, .05, .2, .05], [.8, .13, .05, .007, .01, .003]],
                    [[.256, .072, .295, .355, .008, .015], [.322, .247, .154, .045, .116, .116], [.272, .182, .249, .045, .151, .099],
                     [.295, .217, .285, .05, .115, .037], [.915, .058, .019, .003, .004, .001]],
                    [[.502, .096, .11, .265, .01, .017], [.548, .142, .087, .017, .1, .106], [.558, .091, .114, .026, .122, .089],
                     [.523, .166, .181, .031, .076, .024], [.929, .046, .018, .002, .004, .001]]])
HUE_DARK = np.log([[.026, .047, .924, .004], [.094, .045, .856, .005], [.73, .107, .159, .004], [.026, .056, .512, .405], [.119, .082, .789, .01]])
UNSEEN, RIM = .5, 1.5                 # in the dark: how much it counts that no line is seen there, and the edge of the road
LIGHTS = 10.                          # m ahead: from there on the headlights show what is beside the next lane, too, and behind that it is gone again
GILT, BRIGHT = (.18, -.5, .05), 1.5   # white paint by gilded(), and how that goes with U less V by day; so much brighter is what has a color


class Streak:
  __slots__ = ('d', 'paint', 'over', 'cover', 'lean', 'hue', 'bright', 'two')

  def __init__(self, d, paint, over, cover, lean):
    self.d, self.paint, self.over, self.cover, self.lean, self.hue, self.bright, self.two = d, paint, over, cover, lean, None, 0., None

  @property
  def color(self):                                # None: the light does not tell it
    return None if self.hue is None else 0 if self.hue < YELLOW[0] else 1 if self.hue < YELLOW[1] else 3 if self.hue > BLUE else 2

  @property
  def kind(self):
    if self.paint < CLEAR:
      return 0
    if self.over < STANDS or self.bright < PALE and self.color in (None, 1, 2):
      return 1
    return 2 + 2 * (self.cover > .85) + (self.bright > CRISP)

  @property
  def good(self):
    return self.paint * min(max((max(self.bright, 1.35 if self.color in (0, 1, 3) else 0.) - .95) / .35, .15), 1.2)


def streaks(paint, seen, dark=False):
  """what goes along the road: paint, seen: of ROWS and OUT"""
  shape = len(AT), BLOCK, len(OUT)
  seen = seen.reshape(shape).mean(1) > .5
  p = np.pad(paint.reshape(shape).mean(1) * seen, ((0, 0), (1, 1)))
  p = .25 * p[:, :-2] + .5 * p[:, 1:-1] + .25 * p[:, 2:]
  there, ink = np.take(seen, CELLS), np.take(np.minimum(p / FULL, 1.).astype(np.float32), CELLS)
  n = np.count_nonzero(there, 1)
  mean = np.where(n > .5 * len(AT), ink.sum(1) / np.maximum(n, 1), 0.) - .3 * np.abs(LEANS)[:, None]
  ahead = None
  if dark:
    n = np.count_nonzero(there[:, LIT], 1)
    far = np.where(n > .5 * len(LIT), ink[:, LIT].sum(1) / np.maximum(n, 1), 0.) - .3 * np.abs(LEANS)[:, None]
    ahead, mean = far > mean, np.maximum(mean, far)
  best, top = mean.argmax(0), mean.max(0)
  out, whose = [], [None] * len(OUT)               # the streak that each place across is beside
  tops, aside = top.tolist(), OUT.tolist()
  for i in np.argsort(-top).tolist():
    if tops[i] < LEAST:
      break
    near = whose[i]
    if near is not None:
      if near.two is None and abs(aside[i] - near.d) > PAIR and tops[i] > .5 * near.paint and tops[i] >= max(tops[max(i - 2, 0):i + 3]):
        near.two = aside[i]
      continue
    k = LIT if dark and ahead[best[i], i] else slice(None)
    v, ok = p.ravel()[CELLS[best[i], k, i]], there[best[i], k, i]
    around = sorted(tops[max(i - 12, 0):i + 13])
    new = Streak(aside[i], tops[i], tops[i] - around[len(around) // 2], float((v > .08)[ok].mean()), float(LEANS[best[i]]))
    out.append(new)
    for k in range(max(i - SPAN, 0), min(i + SPAN + 1, len(OUT))):
      if whose[k] is None or abs(aside[k] - new.d) < abs(aside[k] - whose[k].d):
        whose[k] = new
  return out


SPAN = math.ceil(APART / WIDE) - 1
CELLS = np.clip(np.arange(len(OUT)) + np.round(LEANS[:, None] * (AT - MIDST) / WIDE).astype(int)[..., None], 0, len(OUT) - 1)
CELLS += np.arange(len(AT))[:, None] * len(OUT)      # by lean, along and across: which cell of the map
AHEAD = np.flatnonzero((ROWS > SIGHT[0]) & (ROWS < SIGHT[1]))
LIT = np.flatnonzero(AT > LIGHTS)


def paints(found, paint, spots, picture, day=True, dark=False):
  """how yellow or blue each streak is, and how much brighter than the road beside it. spots(x, d): places in the picture and whether they are to be seen;
  picture(u, v): brightness, U, V; day: neither the dark nor lamps color white paint"""
  if not found:
    return
  x = ROWS[AHEAD]
  col = np.round((np.array([[s.d] for s in found]) + np.array([[s.lean] for s in found]) * (x - MIDST) - OUT[0]) / WIDE).astype(int)
  inside = (col > 9) & (col < len(OUT) - 10)
  col = np.clip(col, 10, len(OUT) - 11)
  ink = np.stack([paint[AHEAD, col + k] for k in TO])
  at = col + np.array(TO)[ink.argmax(0)]
  weight = ink.max(0)
  weight = weight * (weight > .08) * inside
  places = np.stack([at, *(at + k for k in FROM)])
  u, v, ok = spots(np.broadcast_to(x, places.shape), OUT[places])
  y, cb, cr = picture(u, v)
  y = np.maximum(y - 16., 0.) + 8
  dark = dark and not day
  if dark:                                        # against white paint in that light
    hue, road = (cr - cb)[0], (cr - cb)[1:].mean(0)
    gilt, more = gilded(hue, y[0] - 8, road, y[1:].mean(0) - 8)
  cb, cr = (cb - 128.) / y, (cr - 128.) / y
  weight = weight * ok.all(0)
  n = weight.sum(1)
  for s, w, k, *q in zip(found, weight, n, *(np.moveaxis(z[0] - z[1:].mean(0), 0, 0) for z in (cb, cr)), y[0] / y[1:].mean(0), strict=True):
    if k > .25:
      s.hue, s.bright = float((w * (q[0] - q[1])).sum() / k) if day else None, float((w * q[2]).sum() / k)
  for s, w, a, b in zip(found, weight, gilt, more, strict=True) if dark else ():
    a, b, k = float((w * a).sum()), float((w * b).sum()), float(w.sum())
    if k > .25 and b > BRIGHT * k:
      s.hue = min(GILT[1] * (a / b - GILT[0]), GILT[2])


def outwards(found, side, own, wide, model=None):
  """our own line and what is in the place of each one beyond it: m to it, and the streak or None. model: m to the next line, if the model knows one"""
  sign, wide = 1 - 2 * side, min(max(wide, 2.8), 3.7)
  first = max((s for s in found if abs(sign * s.d - own) < .6), key=lambda s: s.paint, default=None)
  out, at = [(sign * first.d if first else own, first)], own if first is None else sign * first.d
  for k in range(1, TOP + 1):
    known = model if k == 1 else None
    near = [s for s in found if at + .8 * wide < sign * s.d < at + 1.35 * wide]
    best = max(near, default=None, key=lambda s: s.good - .12 * abs(sign * s.d - at - wide) +
               (.25 if known is not None and abs(sign * s.d - known) < .6 else 0.))
    if best is not None and best.good <= .08:
      best = None
    at = sign * best.d if best else known if known is not None else at + wide
    out.append((at, best))
  return out


def verge(gap, unsure, side):
  """log of how likely the edge of the road is so many m beyond the last line, by what kind of line that is"""
  low, high, more = VERGE[side]
  s = math.hypot(.35, .8 * unsure)
  z = (low - gap) / s if gap < low else (gap - high) / math.hypot(s, more) if gap > high else 0.
  out = np.full(len(KIND), -min(z * z / 2, MISLED))
  if side == 0 and gap > high:                    # and so is the edge
    out[YELLOW_ONE] = 0.
  return out


def total(a):
  """log of the sum of what these are the logs of"""
  most = a.max(-1, keepdims=True)
  return (most + np.log(np.exp(a - most).sum(-1, keepdims=True)))[..., 0]


def alike(streak, place=0, dark=0.):
  """log of how likely each kind of line looks like that. place: 0 is our own, 1 the next one; dark: 0 by day to 1"""
  kind = streak.kind if streak else 0
  looks = (1 - dark) * KIND[:, kind] + dark * KIND_DARK[min(place, 2), :, kind]
  if not kind or not streak.bright or streak.color is None:
    return looks
  hue = (1 - dark) * HUE[:, streak.color] + dark * HUE_DARK[:, streak.color]
  return looks + hue * (FAINTLY if kind == 1 and streak.color != 3 else 1.)


class Sides:
  """The lines are kept in one row, from the leftmost to the rightmost: ours are the two in the middle of it"""
  def __init__(self):
    self.reset()

  def reset(self):
    self.lines = np.zeros((2 * (TOP + 1), len(KIND)))
    self.last = np.zeros(2 * (TOP + 1))           # by where others drive: how likely each of them is the last one
    self.told, self.sure, self.edge, self.scores = [None, None], [False, False], [None, None], [None, None]
    self.fence = [TOP, TOP]                       # which line has posts beside it, on each side
    self.cover = np.full(2 * (TOP + 1), .5)       # how much of each line is painted
    self.still = [0., 0.]                         # m since there was any line to see on that side
    self.tint = np.full(2 * (TOP + 1), np.nan)    # U less V of each line, from afar
    self.dusk = False                             # that was told in the dark
    self.rim = 1.                                 # how much the edge of the road counts
    self.dim = False                              # the model does not see our own lines
    self.asks = [0., 0.]                          # m until it is clear whether a lane has begun or ended there

  def of(self, side, what=None):
    """the lines on that side, ours first"""
    what = self.lines if what is None else what
    return what[TOP::-1] if side == 0 else what[TOP + 1:]

  def changed(self, n):
    """we are n lanes further to the left"""
    k = np.arange(len(self.lines)) - n
    there = (k >= 0) & (k < len(k))
    lines, last, cover, tint = np.zeros_like(self.lines), np.zeros_like(self.last), np.full(len(k), .5), np.full(len(k), np.nan)
    lines[there], last[there], cover[there], tint[there] = self.lines[k[there]], self.last[k[there]], self.cover[k[there]], self.tint[k[there]]
    self.cover, self.tint = cover, tint
    self.lines, self.last, self.edge, self.scores, self.fence = lines, last, [None, None], [None, None], [TOP, TOP]
    self.told = [None if v is None or not 0 <= v + by < TOP else v + by for v, by in zip(self.told, (-n, n), strict=True)]
    self.sure = [sure and v is not None for sure, v in zip(self.sure, self.told, strict=True)]

  def beyond(self):
    """a crossing is behind us"""
    ours = self.lines[TOP:TOP + 2].copy()
    self.lines *= AGAIN
    self.last *= STILL
    self.lines[TOP:TOP + 2] = .5 * ours
    self.tint[:TOP] = self.tint[TOP + 2:] = np.nan
    self.told, self.sure, self.edge, self.scores, self.fence = [None, None], [False, False], [None, None], [None, None], [TOP, TOP]
    self.asks = [0., 0.]

  def passed(self, side, n):
    """a lane has begun or ended beside us: there are n now, unless what is beside us now is another matter"""
    was, scores = self.told[side], self.scores[side]
    if was is not None and scores is not None and n < TOP and scores[n] - scores[was] > -DOUBT:
      self.sure[side] &= n == was
      self.told[side] = n
      self.of(side)[min(n, was):] *= .2
      self.of(side, self.tint)[min(n, was):] = np.nan
    elif n != was:
      self.asks[side] = HEARD

  def pale(self, side):
    """our own line there is white from afar"""
    return bool(self.tint[TOP + side] > PALER)

  def tinged(self, side):
    """our own line there is yellow or blue from afar. That is told at once, line() waits until it is certain"""
    return bool(self.tint[TOP + side] < TINTED[0] or self.tint[TOP + side] > TINTED[1])

  def goes(self, way):
    """so many m farther, whether there is anything to see or not"""
    for side in (0, 1):
      self.still[side] += way
      if self.still[side] > BLIND:
        self.of(side)[:], self.of(side, self.last)[:], self.of(side, self.cover)[:], self.of(side, self.tint)[:] = 0., 0., .5, np.nan
        self.told[side], self.sure[side], self.edge[side], self.scores[side], self.fence[side], self.still[side] = None, False, None, None, TOP, 0.

  def look(self, marks, x, lines, probs, edges, stds):
    """marks: what has the picture, the map and the way"""
    tidy = marks.tidy
    way, self.dim = min(abs(tidy.driven), 10.), bool(tidy.lost or max(probs[1:3]) < .3)
    if way < .3 or self.dim:
      return
    paint, seen = (v.reshape(PLACES[0].shape) for v in np.moveaxis(tidy.ground(marks, PLACES[0][:, :1], PLACES[1]), -1, 0)[[0, 3]])
    dark = marks.light < DARK[0]
    found = streaks(paint, seen > .5, dark)
    paints(found, paint, lambda along, aside: marks.spots(tidy.to(along, aside)), marks.colors_at, marks.day and not marks.lit, dark)
    here = [float(np.interp(8., *tidy.of(np.stack([x, y], 1)).T)) for y in (*lines, *edges)]
    chains = [outwards(found, side, tidy.width / 2, tidy.width, sign * here[3 * side] if probs[3 * side] > .5 else None) for side, sign in SIDES]
    posts = [tidy.of([marks.ahead(b.p)])[0] for b in marks.posts.posts if b.alpha > 0]
    ours = [(line.close, line.color[0], line.color[1]) for line in marks.lines[1:3]]
    drive = [(*map(float, tidy.of([v[:2]])[0]), float(v[2])) for v in marks.traffic]
    self.add(way, tidy.width, chains, [(sign * here[4 + side], stds[side]) for side, sign in SIDES], [(float(p[0]), float(p[1])) for p in posts], ours, drive,
             marks.light)

  def add(self, way, wide, chains, edges, posts, ours, drive, light=99.):
    """what one look tells. chains: outwards() of each side; edges: m to that of the road, and how unsure that is; posts: along, to the left;
    ours: how much is known of the color of our two lines, and how yellow and how blue they are; drive: others, along, to the left, and how fast;
    light: how bright the road is"""
    self.lines *= math.exp(-way / FADE)
    blind = [not any(streak and streak.kind for _, streak in chain) for chain in chains]      # not even our own line: snow, or somebody is in the way
    weight, ease, dark = min(way, 6.) / WEIGHT, 1 - math.exp(-way / EASE), min(max((DARK[0] - light) / (DARK[0] - DARK[1]), 0.), 1.)
    for (side, _), chain in zip(SIDES, chains, strict=True):
      if blind[side]:
        continue
      self.still[side], tint = 0., self.of(side, self.tint)
      for n, (_, streak) in enumerate(chain):
        if streak and streak.kind and streak.hue is not None:
          fast = .25 if TINTED[0] < streak.hue < TINTED[1] else .6      # that it is another one is to be known soon
          tint[n] = streak.hue if np.isnan(tint[n]) else tint[n] + fast * (streak.hue - tint[n])
          self.dusk = dark > 0
        elif streak and streak.kind and self.dusk and not dark:
          tint[n] *= math.exp(-way / LEFT)
      like = np.array([alike(streak, n, dark) for n, (_, streak) in enumerate(chain)])
      like = np.maximum(like - like.max(1, keepdims=True), UNLIKE)
      like[[n > 0 and not (streak and streak.kind) for n, (_, streak) in enumerate(chain)]] *= 1 + dark * (UNSEEN - 1)
      self.of(side)[:] += weight * like
      for n, (_, streak) in enumerate(chain):
        if streak and streak.kind > 1:
          self.of(side, self.cover)[n] += .15 * (streak.cover - self.of(side, self.cover)[n])
      new = np.array(edges[side])
      self.edge[side] = new if self.edge[side] is None else self.edge[side] + ease * (new - self.edge[side])
    self.lines = np.maximum(self.lines, self.lines.max(1, keepdims=True) - MOST)
    self.last *= math.exp(-way / LASTS)
    at = [np.array([d for d, _ in chain]) for chain in chains]
    for along, d, speed in drive:
      if DRIVES < along < FAR and abs(d) < 14:
        side = 0 if d > 0 else 1
        over = np.clip((abs(d) - at[side] - .2) / .4, -20, 20)
        if speed > 0:                             # he goes our way: the last line is beyond him
          self.of(side, self.last)[:] -= WITH / (1 + np.exp(-over))
        elif side == 0:                           # he comes towards us: it is on this side of him
          self.of(side, self.last)[:] -= AGAINST / (1 + np.exp(over + 1))
    self.last = np.maximum(self.last, -8.)
    self.rim = 1 + dark * (RIM - 1)
    for (side, sign), chain in zip(SIDES, chains, strict=True):
      fenced = [sign * d for along, d in posts if 4 < along < 35]
      self.fence[side] = next((n for n, (d, _) in enumerate(chain[:TOP]) if sum(abs(v - d) < .8 for v in fenced) >= 2), TOP)
      if not blind[side]:
        self.asks[side] = max(self.asks[side] - way, 0.)
        self.count(side, chain, wide, ours[side])

  def doubtful(self, side, yellow):
    """whether nobody is to go by the number there. Beyond a yellow line are mostly those who come towards us, and nobody drives through posts.
    yellow: how yellow our line is from close by"""
    n = self.told[side] or 0
    return bool(self.asks[side] or n and (yellow > TINGED or (self.of(side, self.tint)[:n] < TINTED[0]).any() or n > self.fence[side]))

  def count(self, side, chain, wide, ours):
    lines = self.of(side).copy()
    close, yellow, blue = ours
    if close > SEEN:
      lines[0] += OWN[:, 0 if yellow > .5 else 2 if blue > .5 else 1]
    every = total(lines)
    within, _, none = (total(lines + prior) - every for prior in PRIOR[side])
    within[0] = total(lines[0] + WORN[side]) - every[0]
    beyond = np.repeat(none[:, None], len(KIND), 1)
    if side == 0:
      beyond[:, YELLOW_ONE] = total(lines + OPPOSITE) - every
    score = np.zeros(TOP)
    for n in range(TOP):
      at, (edge, unsure) = chain[n][0], self.edge[side]
      if n and chain[n][1] is None:               # it is somewhere beside the edge
        low, high, _ = VERGE[side]
        at = min(max(edge - (low + min(high, 1.)) / 2, chain[n - 1][0] + NEXT[0] * wide), chain[n - 1][0] + NEXT[1] * wide)
      score[n] = within[:n].sum() + total(lines[n] + PRIOR[side][1] + self.rim * verge(edge - at, unsure, side) + beyond[n + 1:].sum(0)) - every[n]
    score += np.maximum(self.of(side, self.last)[:TOP], -TOLD)
    score[self.fence[side] + 1:] -= POSTS
    self.scores[side] = score - score.max()
    best, was = int(score.argmax()), self.told[side]
    more = float(score[best] - np.delete(score, best).max())
    if was is None:                               # by the width alone nobody counts lanes
      self.told[side] = best if more > KNOWN and (lines[:, :NOTHING].max(1) > lines[:, NOTHING]).any() else None
    elif best != was and score[best] - score[was] > OTHER:
      self.told[side] = best
    self.sure[side] = self.told[side] == best and more > (SURE if not self.sure[side] else OTHER)

  def line(self, place):
    """what the line is, as far as that is clear. place: 0 and 1 are ours, less is farther to the left"""
    k = TOP + place
    if not 0 <= k < len(self.lines):
      return None
    side, n = (0, -place) if place < 1 else (1, place - 1)
    v, told = self.lines[k], self.told[side]
    if told is not None and n <= told and v.any():      # a blue line is never the last one
      v = v + PRIOR[side][int(n == told)]
      v[NOTHING] = self.lines[k][NOTHING]
    best = int(v.argmax())
    if best == NOTHING or v[best] - np.delete(v, best).max() <= CLEARLY:
      return None
    return ('solid', 'blue') if best == BLUE_ONE and self.cover[k] > WHOLE else LOOKS[best]


