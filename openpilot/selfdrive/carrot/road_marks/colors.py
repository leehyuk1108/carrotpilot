"""What the colors of the road tell: the bands that lead to an exit (pink, green), as they are painted on Korean motorways along the
middle of a lane, and orange posts on our lane's lines farther ahead than posts.py can tell one from the next.

Both go by how much a place differs from the road beside it, as lamps, evening light and concrete color all of it. In the dark the
colors are as faint as the road is dark, white paint takes the color of the lamps, and a wet road shines in that of every light ahead.
"""
import numpy as np

DAY = 34.                          # marks.light, by day
LAMPS = -.10                       # U of the road by its brightness: less, and lamps light it, however bright the picture is
AMBER = .085                       # V: they are so yellow or red that no color can be told
AHEAD = np.arange(8., 26., .5)
ACROSS = np.arange(-6., 6.01, .1)  # m from the middle of our lane, left positive
WIDE = .25, .95                    # a band
PAINTED = .55                      # of its length: there are white arrow heads in it, and cars on it
FAR = np.arange(14., 62.)          # posts
ASIDE = np.arange(-.45, .46, .1)
HIGH = np.arange(.25, .75, .1)
ORANGE, ROW = 9., 9                # so much more than the road, over so many metres on end (they stand 3 to 8 m apart, and hide each other)
HIDES = 2.6                        # m from the middle of a car: its lamps are red

# In the dark. All colors by the brightness of their place
NIGHT = np.arange(6., 26., .5)     # ahead: headlights reach no farther than AHEAD
BESIDE = 7, 8                      # steps of ACROSS from a place in a band: there is road
TINT, EDGE = .05, .055             # of a band; more than white paint would have there
EVEN, MOST = .085, .27             # paint has the same color all along and is pale. What shines on the road is neither
LIT = 1.15                         # and headlights make paint brighter than the road, not what shines on it
TRACE, SOME, LITTLE = .08, .3, .1  # a green band in the red of a car's lamps: much less red than white paint would be in SOME of its length


def pieces(on):
  """from where to where it is so, as far as it is as wide as a band"""
  ends = np.flatnonzero(np.diff(np.concatenate([[0], on.astype(int), [0]]))).reshape(-1, 2)
  return [(a, b) for a, b in ends if WIDE[0] < (b - a) * .1 < WIDE[1]]


def median(z, good, axis):
  """of those that are good; 0 where there is none"""
  z, count = np.sort(np.where(good, z, np.inf), axis), good.sum(axis)
  middle = np.take_along_axis(z, np.expand_dims(np.maximum(count - 1, 0) // 2, axis), axis).squeeze(axis)
  return np.where(count > 0, middle, 0.)


def blur(z):
  """the sum of the 3 x 3 around each place"""
  z = np.pad(z, 1)
  z = z[:-2] + z[1:-1] + z[2:]
  return z[:, :-2] + z[:, 1:-1] + z[:, 2:]


class Guide:
  __slots__ = ('name', 'color', 'off', 'hits', 'alpha')

  def __init__(self, name, color, off):
    self.name, self.color, self.off, self.hits, self.alpha = name, color, off, 1, 0.


class Colors:
  def __init__(self):
    self.guides, self.names, self.posts, self.time = [], 0, [0., 0.], None

  def reset(self):
    self.guides, self.posts = [], [0., 0.]

  def see(self, marks, picture, uv_offset, x, lines, probs, cars):
    """x, lines, probs: the model's lane lines (y left positive); cars: x, y of the others"""
    m, width, height = marks.view, *marks.limits

    def color(px, py, pz):           # U and V there, and which of the places are in the picture
      q = [m[i, 0] * px + m[i, 1] * py + m[i, 2] * pz + m[i, 3] for i in range(3)]
      u, v = (q[0] / q[2]).astype(int), (q[1] / q[2]).astype(int)
      good = (u > 2) & (u < width - 3) & (v > 2) & (v < height - 1)
      at = uv_offset + np.where(good, v, 0) // 2 * marks.uv_stride + np.where(good, u, 0) // 2 * 2
      return picture[at].astype(np.float32) - 128, picture[at + 1].astype(np.float32) - 128, good, np.where(good, v, 0) * marks.stride + np.where(good, u, 0)
    dark = marks.light < DAY
    if max(probs[1], probs[2]) >= .4:
      middle = (lines[1] + lines[2]) / 2 if min(probs[1], probs[2]) > .4 else lines[1] - 1.7 if probs[1] > probs[2] else lines[2] + 1.7
      way = np.interp(NIGHT, x, middle)
      u, v, good, at = color(NIGHT[:, None], way[:, None] + ACROSS, 0.)
      light = picture[at].astype(np.float32) - 16
      if good.sum() > 1000:
        dark = dark or np.median(u[good]) / (np.median(light[good]) + 7) < LAMPS
      if dark:
        self.follow(self.by_night(light, u, v, good, [(cx, cy - np.interp(cx, x, middle)) for cx, cy in cars]))
      else:
        self.bands(color, x, middle)
    elif dark:
      self.follow([])
    for n in (0, 1):                      # by night lamps and what shines on the road look the same; posts.py sees them nearby
      seen = not dark and probs[n + 1] > .4 and self.row(color, x, lines[n + 1], cars)
      self.posts[n] = min(self.posts[n] + .5, 1.5) if seen else max(self.posts[n] - .25, 0.)

  @staticmethod
  def by_night(light, u, v, good, cars):
    """the bands: (color, where across). light, u, v: at NIGHT x ACROSS; cars: x and how far left of the middle of our lane"""
    for cx, cy in cars:
      if cx > 0:
        good = good & ~((NIGHT[:, None] > cx - 1.5) & (np.abs(ACROSS - cy) < 1.4))
    count = blur(good.astype(np.float32))
    light, u, v = (blur(np.where(good, z, 0.)) / np.maximum(count, 1.) for z in (light, u, v))
    good = good & (count > 4)
    rows = good.sum(1) > 40
    if rows.sum() < 10:
      return []
    light, u, v, good = light[rows], u[rows], v[rows], good[rows]
    l0, u0, v0 = (median(z, good, 1)[:, None] for z in (light, u, v))
    if np.median(v0) / (np.median(l0) + 7) > AMBER:
      return []
    good &= good.sum(0) >= 10             # at least five metres of it
    gain = (light + 7) / (l0 + 7)
    u, v = ((z - z0 * gain) / (light + 7) for z, z0 in ((u, u0), (v, v0)))
    near = [np.clip(np.arange(len(ACROSS)) + s * k, 0, len(ACROSS) - 1) for k in BESIDE for s in (-1, 1)]
    count = np.maximum(sum(good[:, k] for k in near), 1)
    side, dim = (sum(np.where(good, z, 0.)[:, k] for k in near) / count for z in (v, gain))
    lit = gain / np.maximum(dim, .1)
    good &= dim > 0
    # what white paint would show there: as red as the road beside it, or less, if that only shines on it
    white = side / np.maximum(lit, 1.)
    pink, green = v - np.maximum(side, white), v - np.minimum(side, white)
    tint, blue, bright = median(v, good, 0), median(u, good, 0), median(lit, good, 0)
    count = np.maximum(good.sum(0), 1)
    traces = ((green < -TRACE) & good).sum(0) > SOME * count
    traces &= (median(green, good, 0) < -.02) & (tint < TINT) & (blue < 0) & (bright > 1.4)
    traces &= (((pink > EDGE) & good).sum(0) < LITTLE * count) & (np.abs(ACROSS) < 1.2)
    found = []
    for name, by, on in (('pink', pink, (tint > TINT) & (median(pink, good, 0) > EDGE) & (blue > -.9 * tint)),
                         ('green', green, (tint < -TINT) & (median(green, good, 0) < -EDGE) & (blue > .8 * tint) & (blue < -.5 * tint)),
                         ('green', None, traces)):
      for a, b in pieces(on & good.any(0)):
        off, part = float(ACROSS[a:b].mean()), good[:, a:b]
        # on our own lines stand posts, and snow lies there
        if abs(abs(off) - 1.7) < .45 or abs(off) > 4.5 or np.median(bright[a:b]) < LIT or any(name == n and abs(off - o) < .8 for n, o in found):
          continue
        if by is not None:
          c = slice((a + b) // 2 - 1, (a + b) // 2 + 1)
          if np.std(by[:, c][good[:, c]]) > EVEN or np.percentile(np.abs(by[:, a:b][part]), 95) > MOST:
            continue
        found.append((name, off))
    return found

  def bands(self, color, x, middle):
    way = np.interp(AHEAD, x, middle)
    u, v, good, _ = color(AHEAD[:, None], way[:, None] + ACROSS, 0.)
    enough = good.sum(1) > 40
    if enough.sum() < 15:
      return
    u, v, good = u[enough], v[enough], good[enough]
    u -= np.nanmedian(np.where(good, u, np.nan), 1)[:, None]
    v -= np.nanmedian(np.where(good, v, np.nan), 1)[:, None]
    found = []
    # a yellow line is far less blue than either, a blue one much more
    for name, on in (('pink', (v > 6) & (u > -.45 * v)), ('green', (v < -5) & (u > v) & (u < -.5 * v))):
      rows = good.sum(0)
      part = np.where(rows >= 12, (on & good).sum(0) / np.maximum(rows, 1), 0.) > PAINTED
      found += [(name, float(ACROSS[a:b].mean())) for a, b in pieces(part)]
    self.follow(found)

  def follow(self, found):
    free = list(self.guides)
    for name, off in found:
      old = min((g for g in free if g.color == name and abs(g.off - off) < .8), key=lambda g: abs(g.off - off), default=None)
      if old is None:
        self.names += 1
        self.guides.append(Guide(self.names, name, off))
      else:
        free.remove(old)
        old.off, old.hits = old.off + .5 * (off - old.off), min(old.hits + 1, 6)
    for g in free:
      g.hits -= 1
    self.guides = [g for g in self.guides if g.hits > 0]

  @staticmethod
  def row(color, x, line, cars):
    """Something orange above the ground all along that line"""
    way = np.interp(FAR, x, line)
    u, v, good, _ = color(FAR[:, None, None], way[:, None, None] + ASIDE[:, None], HIGH)
    beside = np.concatenate([np.arange(-1.6, -.9, .1), np.arange(1., 1.7, .1)])
    u0, v0, _, _ = color(FAR[:, None], way[:, None] + beside, 0.)
    u, v = u - np.median(u0, 1)[:, None, None], v - np.median(v0, 1)[:, None, None]
    # behind them lies the road beyond, with what is painted on it: a pink band is not less blue than the road, a yellow line far more so
    red = np.where(good & (u < -.25 * v) & (u > -1.1 * v), v, -99.).max((1, 2))
    for cx, cy in cars:
      if abs(cy - np.interp(cx, x, line)) < HIDES:
        red[(FAR > cx - 6)] = -99.          # and what is behind him is not seen
    red = np.maximum.reduce([np.roll(red, k) for k in (-1, 0, 1)])
    run = best = 0
    for one in red > ORANGE:
      run = run + 1 if one else 0
      best = max(best, run)
    return best >= ROW

  def tell(self, now, width):
    """(the bands, posts far ahead on our left and right line); y to the right"""
    step = min(max(now - self.time, 0.), .5) if self.time is not None else 0.
    self.time = now
    for g in self.guides:
      g.alpha = min(g.alpha + step / .4, 1.) if g.hits >= 3 else max(g.alpha - step / .4, 0.)
    width = width or 3.4
    return [dict(id=g.name, color=g.color, y=round(-g.off, 2), lane=int(np.clip(round(-g.off / width), -3, 3)), alpha=round(g.alpha, 2))
            for g in self.guides if g.alpha > 0], [bool(p >= 1.) for p in self.posts]
