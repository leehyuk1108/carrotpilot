"""What the colors of the road tell by day: the bands that lead to an exit (pink, green), as they are painted on Korean motorways along the
middle of a lane, and orange posts on our lane's lines farther ahead than posts.py can tell one from the next.

Both go by how much a place differs from the road beside it, as lamps, evening light and concrete color all of it.
"""
import numpy as np

DAY = 34.                          # marks.light: in the dark every wet road shines in the color of the lamps
AHEAD = np.arange(8., 26., .5)
ACROSS = np.arange(-6., 6.01, .1)  # m from the middle of our lane, left positive
WIDE = .25, .95                    # a band
PAINTED = .55                      # of its length: there are white arrow heads in it, and cars on it
FAR = np.arange(14., 62.)          # posts
ASIDE = np.arange(-.45, .46, .1)
HIGH = np.arange(.25, .75, .1)
ORANGE, ROW = 9., 9                # so much more than the road, over so many metres on end (they stand 3 to 8 m apart, and hide each other)
HIDES = 2.6                        # m from the middle of a car: its lamps are red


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
    if marks.light < DAY:
      for g in self.guides:
        g.hits -= 1
      self.guides = [g for g in self.guides if g.hits > 0]
      self.posts = [max(p - .25, 0.) for p in self.posts]
      return
    m, width, height = marks.view, *marks.limits

    def color(px, py, pz):           # U and V there, and which of the places are in the picture
      q = [m[i, 0] * px + m[i, 1] * py + m[i, 2] * pz + m[i, 3] for i in range(3)]
      u, v = (q[0] / q[2]).astype(int), (q[1] / q[2]).astype(int)
      good = (u > 2) & (u < width - 3) & (v > 2) & (v < height - 1)
      at = uv_offset + np.where(good, v, 0) // 2 * marks.uv_stride + np.where(good, u, 0) // 2 * 2
      return picture[at].astype(np.float32) - 128, picture[at + 1].astype(np.float32) - 128, good
    self.bands(color, x, lines, probs)
    for n in (0, 1):
      seen = probs[n + 1] > .4 and self.row(color, x, lines[n + 1], cars)
      self.posts[n] = min(self.posts[n] + .5, 1.5) if seen else max(self.posts[n] - .25, 0.)

  def bands(self, color, x, lines, probs):
    if max(probs[1], probs[2]) < .4:
      return
    middle = (lines[1] + lines[2]) / 2 if min(probs[1], probs[2]) > .4 else lines[1] - 1.7 if probs[1] > probs[2] else lines[2] + 1.7
    way = np.interp(AHEAD, x, middle)
    u, v, good = color(AHEAD[:, None], way[:, None] + ACROSS, 0.)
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
      ends = np.flatnonzero(np.diff(np.concatenate([[0], part.astype(int), [0]]))).reshape(-1, 2)
      found += [(name, float(ACROSS[a:b].mean())) for a, b in ends if WIDE[0] < (b - a) * .1 < WIDE[1]]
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
    u, v, good = color(FAR[:, None, None], way[:, None, None] + ASIDE[:, None], HIGH)
    beside = np.concatenate([np.arange(-1.6, -.9, .1), np.arange(1., 1.7, .1)])
    u0, v0, _ = color(FAR[:, None], way[:, None] + beside, 0.)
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
