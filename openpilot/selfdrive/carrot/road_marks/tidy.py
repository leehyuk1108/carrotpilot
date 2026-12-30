"""The road as a tidy drawing: lanes of one width side by side along one smooth curve, and what was found on the road set
straight into them. What it looks like counts here, not where exactly each stripe is."""
import math
import zlib
from collections import defaultdict

import numpy as np

from openpilot.selfdrive.carrot.road_marks.beside import TOP
from openpilot.selfdrive.carrot.road_marks.crossroads import Crossroads
from openpilot.selfdrive.carrot.road_marks.edges import Edge
from openpilot.selfdrive.carrot.road_marks.margins import Margin
from openpilot.selfdrive.carrot.road_marks.shapes import outlines
from openpilot.selfdrive.carrot.road_marks.ways import along

ALONG = np.arange(-10., 101., 5.)     # where the middle of the lane is told, metres ahead
FIT = np.arange(0., 81., 4.)
HOLD = .8                             # s something must look otherwise before it is shown so
TWIN = .3                             # and one yellow line two, or two one: that is known from some looks by then
SEEN = 1.                             # s after it was last looked at a line still counts as seen
KEEP = 6., 80.                        # s and m a line stays without a sign of it: for as long as the car stands
BESIDE = 9.                           # m to the side: posts there still stand on this road
PITCH = .9                            # from one bar of a crosswalk to the next
APART = 8.                            # two crosswalks closer than this are one, placed anew: from further away it was placed worse
ODD = 3                               # of the model's looks in a row see the way in the same other place, before that is believed
LAST = 60.                            # up to where marks are told
LEFT = 2.                             # and by so much the car has turned off from the road it was on: that is not the one ahead of it
OVER = .25, 1.5                       # lanes from the middle of ours, and s after that: we may be going into the next one
# but not when the road runs that much across: then we turn off. When the model says that it changes lanes, that many m/s, up to the second
LEAN = .2, .35, 1.7
# only the signal, for now or for long: lanes aside, m/s to the side and how sure the model is of the lines; and lanes from there to where we have them
QUIET = .12, .15, .5, .3
OTHER = 1.2, .5                       # s for which the model is sure of other lanes than ours, until it is believed: when somebody says that we
#                                       go over, and when nobody does
DIM = 2.5, 5.                         # m a second: while we change lanes the model is not sure for some seconds, however fast we go; no longer than that many
MOST_BESIDE = TOP - 1                 # lanes to one side of ours
OPENS = .8                            # of its width a lane has to have where the line beside it begins, and .3 where that ends
BEHIND = -12.                         # m: what begins or ends there is no longer to be seen
NOT_AGAIN = 250.                      # m for which it is not told again that a lane begins or ends there, when it was none
SLANTS = np.linspace(-.12, .12, 49)   # how much the lines may run across ours, m a metre
EVENLY = np.arange(-6., 26.)          # m ahead, where that is seen
PLAIN = 1.25                          # they stand out so much more that way than as we have them
ASIDE = -4., 50.                      # m ahead, where a line that goes over to another place is not followed
# m from a line of the model's there is no paint at all; and up to so much farther out there is: how much, and how sure the model is at most
PAINTED = .5, 2., .12, .95
CURB = .4, .4, 1.4                    # but no line beyond the edge of the road: so much farther, and so much for each m it is unsure; from there on it is
# lanes: a painted line that is nearer to one of ours is that one; how much paint there has to be; and for each lane beyond ours that much tells nothing,
# since not all of them are as wide
PAINT = .3, .1, .12


def number(*name):
  return zlib.crc32(repr(name).encode())


def joined(ranges):
  """x0, x1, x2, x3, ...: in order, none within another"""
  out = []
  for a, b in sorted(zip(ranges[::2], ranges[1::2], strict=True)):
    if out and a <= out[-1]:
      out[-1] = max(out[-1], b)
    else:
      out += [a, b]
  return out


class Line:
  def __init__(self, look):
    self.look, self.other, self.since, self.alpha = look, None, 0., 0.
    self.met = 0., 0.                             # when there was last a sign of it, and m since
    self.known = False                            # what it looks like was seen in the picture
    self.seen = -1e9                              # when that was, last
    self.twin, self.pairs = 0., 0                 # what speaks for two yellow ones side by side (-1 to 4), and from how many looks
    self.tried, self.rolled = 0, 0.               # how often it was looked at for that, and m driven since that told something
    self.odd = False                              # at the last of them it was otherwise than it is told
    self.begin = self.end = None                  # it is only there from so far ahead, or up to there
    self.bends = None                             # x0, x1, y0, y1: it goes from so much to the left of its place to so much

  def move(self, way):
    self.begin, self.end = (v if v is None else v - way for v in (self.begin, self.end))
    if self.bends:
      self.bends = self.bends[0] - way, self.bends[1] - way, *self.bends[2:]

  def aside(self, x):
    """how much to the left of its place it is, so far ahead"""
    return np.interp(x, self.bends[:2], self.bends[2:]) if self.bends else 0.

  def told(self):
    """as it is in the message: y right positive"""
    out = {}
    if self.begin is not None and self.begin > BEHIND or self.end is not None:
      out |= dict(begin=round(float(self.begin), 2) if self.begin is not None else -1000., end=round(float(self.end), 2) if self.end is not None else 1000.)
    if self.bends and (self.bends[1] > BEHIND or self.bends[3]):
      out['bends'] = [round(float(v), 2) for v in (*self.bends[:2], -self.bends[2], -self.bends[3])]
    return out

  def hold(self, look, now, known=False):
    if look == self.look or known:                # known: that it is another line now has been told long enough
      self.look, self.other = look, None
    elif look != self.other:
      # one color, now with one stripe and now with two: the color has been told all that time
      if self.other is None or look[1] == self.look[1] or look[1] != self.other[1]:
        self.since = now
      self.other = look
      if now - self.since > HOLD:
        self.look, self.other = look, None
    elif now - self.since > (TWIN if look[1] == self.look[1] == 'yellow' and {look[0], self.look[0]} == {'solid', 'doubleSolid'} else HOLD):
      self.look, self.other = look, None


class Row:
  """something right across the road, or an arrow in its lane; p: its place in the world"""
  def __init__(self, name, p, **what):
    self.name, self.p, self.alpha, self.lost, self.moved = name, p, 0., False, 0
    self.first = 0                                # the line its bars are counted from: that remains the same one
    self.seen = np.array([p, p])                  # the nearest and the farthest of what was found, whichever lane it is counted from
    self.__dict__.update(what)


class Tidy:
  def __init__(self):
    self.names, self.crossroads = 0, Crossroads()
    self.middle, self.anew = None, False          # anew: this is another road than at the last look
    self.reset()

  def reset(self):
    self.anew = self.anew or self.middle is not None
    self.middle, self.width, self.pose = None, 3.4, None
    self.on, self.blind, self.before, self.time, self.odd, self.looked = 0., 0., False, None, [], None
    self.lines, self.rows, self.arrows, self.posts, self.beside, self.oncoming = {}, [], [], {}, {}, 0.
    self.facing = 0.                              # how sure there is a lane the other way
    self.edges = Edge(), Edge()                   # left, right
    self.margins, self.goes = (Margin(1), Margin(-1)), [None, None]      # and where a lane begins or ends there: a Step
    self.gilt = set()                             # the sides where a line between two of our lanes looks yellow
    self.none = [(0, 0, 0.)] * 2                  # from how many lanes to how many it was none, and how far that still holds
    self.off = 0.                                 # m from the left line to the lanes the other way: more, where there is hatched ground between
    self.want, self.span, self.stand, self.first, self.last, self.more = set(), (0, 1), [], 0, 1, 0
    self.over, self.other, self.when = 0., 0., None      # s: we may still be changing lanes; the model has had the lanes elsewhere for so long then
    self.still = self.quiet = self.said = False               # nobody but the signal says that we go there; and we do not
    self.unseen = self.since = 0.                 # s for which nothing told of the lines, and since the look before this one
    self.driven = 0.                              # m between the last two looks
    self.bare = [0., 0.]                          # m for which there is no paint where the model has our lines, but some farther out
    self.rims = [math.inf, math.inf]              # m to the left and to the right, beside the car: farther out there is no line of this road
    self.gone = 0.                                # how far to the left the middle was beside the car at the last look
    self.way, self.crossed = 0, False             # and to which side we go, once it is known: 1 left, -1 right; and whether we went over the line

  # ---- the way, as y (left positive) at ALONG ----
  def carry(self, marks):
    """the car has moved: the same way seen from where it is now"""
    if self.middle is None or np.array_equal(self.pose, marks.pose):
      return
    c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
    p = self.pose[:2] + np.stack([c * ALONG - s * self.middle, s * ALONG + c * self.middle], 1)
    p = along(marks.ahead(p))
    if len(p) < 4:                                # turned too far away from it
      self.reset()
      return
    way = -float(marks.ahead(self.pose[:2])[0])
    for v in (*self.edges, *self.margins, *self.lines.values()):
      v.move(way)
    end = p[-1] + (p[-1] - p[-2]) * 20
    self.middle = np.interp(ALONG, np.append(p[:, 0], end[0]), np.append(p[:, 1], end[1]))
    self.pose = marks.pose.copy()

  def changing(self, marks):
    """Whether we may be on the way into the next lane. The model is not sure of the lines then, and has them more where they are for a
    car in the middle of a lane: they run along beside it, and back when it is over. What the car did itself is known better."""
    now, changes = getattr(marks, 'time', None) or 0., getattr(marks, 'changes', 0)
    self.since, self.when, self.way = max(now - self.when, 0.) if self.when is not None else 0., now, 0
    step = min(self.since, .5)
    if self.middle is None:
      self.over = 0.
      return step
    y, lean = self.at(0.)
    if abs(lean) > self.most(marks) or getattr(marks, 'speed', 0.) < 4:
      self.over = 0.
    else:
      self.over = OVER[1] if changes or marks.signal or abs(y) > OVER[0] * self.width else max(self.over - step, 0.)
      self.way = changes if changes else marks.signal if lean * marks.signal < -.004 else 0
    self.crossed = self.crossed and self.over > 0
    self.still, self.said = not changes, bool(changes or marks.signal)
    return step

  @staticmethod
  def most(marks):
    return max(LEAN[0], min(LEAN[1], LEAN[2] / max(getattr(marks, 'speed', 0.), 1.))) if getattr(marks, 'changes', 0) else LEAN[0]

  def going(self, marks, ahead):
    """While we may be changing lanes: m to the left that the road has gone beside the car since the last look, and its way at those places
    from there. None: the model's lines tell."""
    if self.middle is None or not self.over or self.lost:
      return None
    self.carry(marks)
    if self.middle is None:
      return None
    now = self.at(0.)[0]
    return float(now - self.gone), self.at(ahead)[0] - now

  def leaves(self):
    """whether the line to the left of us, and that to the right, goes aside there, since a lane begins or ends beside ours: it does not tell
    where our lane is then, nor which way that runs"""
    return [g is not None and min(g.a, g.b) == 0 and g.x0 < ASIDE[1] and g.x1 > ASIDE[0] for g in self.goes]

  def onto(self, found):
    """what is painted on the road says best where the lanes are: m that they are farther to the left, or None"""
    y, (left, right) = self.at(0.)[0], self.leaves()
    found = [f for f in found if not (left and f[0] - y > .3 * self.width or right and f[0] - y < -.3 * self.width)]
    off = [((d - y - .5 * self.width + self.width * PAINT[0]) % self.width - self.width * PAINT[0], v, abs(d - y) / self.width - .5) for d, v, _ in found if v]
    off = [(math.copysign(max(abs(by) - PAINT[2] * self.width * max(round(far), 0), 0.), by), v, round(far) < 1) for by, v, far in off
           if abs(by) < PAINT[0] * self.width]
    if sum(v for _, v, _ in off) <= PAINT[1]:
      return None
    told = [(by, v) for by, v, near in off if near or by]      # one far off that may well be in its place does not say that all are
    return sum(by * v for by, v in told) / max(sum(v for _, v in told), PAINT[1])

  def shift(self, n):
    """into another lane: the road stays where it is, only counted from there"""
    self.middle = self.middle + n * self.width
    self.lines = {k + n: v for k, v in self.lines.items()}
    self.beside = {k + n: v for k, v in self.beside.items()}
    self.edges[0].aside(-n * self.width)
    self.edges[1].aside(n * self.width)
    self.margins[0].aside(-n, self.width)
    self.margins[1].aside(n, self.width)
    self.none = [(a + by, b + by, left) for by, (a, b, left) in zip((-n, n), self.none, strict=True)]
    for a in self.arrows:
      a.lane -= n
    for a in self.rows:
      a.left += n
      a.right += n
      a.first += n

  def measure(self, x, lines, probs, moved, step=0., found=(), lean=LEAN[0], speed=99.):
    """the middle of the lane from the model's lines; how many lanes to the left that is of the last one, or None: not to be believed"""
    done, leaves = 0, self.leaves()
    if leaves[0] != leaves[1] and probs[2 if leaves[0] else 1] > .3:
      probs = np.array(probs, float)
      probs[[0, 1] if leaves[0] else [2, 3]] *= .1
    paint = self.onto(found) if self.over and self.middle is not None else None
    if paint is not None:                         # the road goes to the other side beside us: what is seen going with us is taken for it by mistake
      self.middle, self.blind = self.middle + (.08 if paint * self.way > 0 else .3) * paint, 0.
      self.unseen = 0.
    if self.way and not self.crossed and self.middle is not None and not leaves[self.way < 0]:
      # the line that we go to: until we are over it the model has it, however unsure
      ours = float(np.interp(8., ALONG, self.middle)) + self.way * self.width / 2
      by = float(np.interp(8., x, lines[1 if self.way > 0 else 2])) - ours
      if -.5 * self.width < by * self.way < 0:
        self.middle = self.middle + (1 - math.exp(-3 * step)) * by
    if self.over and self.middle is not None and abs(y := float(np.interp(min(4., .3 * speed), ALONG, self.middle))) > (.55 if self.way else .7) * self.width:
      done, self.crossed = -round(y / self.width), True        # over the line: later, when nobody says that we are going to
      self.shift(done)
    here = [float(np.interp(0., x, y)) for y in lines]
    p1, p2 = float(probs[1]), float(probs[2])
    if not self.over and self.middle is not None:
      self.painted(here, probs, found)
    if self.way and leaves[self.way < 0] and self.middle is not None:
      # into a lane that begins there: the model has the lines lean across, our way does so too late
      lean_, w = float(np.interp(20., ALONG, self.middle) - self.at(0.)[0]) / 20, np.array(probs) ** 2
      more = lean_ - float(sum(k * (np.interp(20., x, y) - h) for k, y, h in zip(w, lines, here, strict=True)) / max(w.sum(), 1e-6)) / 20
      if more * self.way > 0:
        self.middle = self.middle - (1 - math.exp(-4 * step)) * min(max(p1, p2) / .3, 1.) * min(abs(more), .1) * self.way * ALONG
    if self.middle is not None:
      mid = (here[1] + here[2]) / 2
      aside = abs(float(np.interp(1.5, x, lines[1]) + np.interp(1.5, x, lines[2])) / 2 - mid) / 1.5 * speed
      self.quiet = self.still and min(p1, p2) > QUIET[2] and aside < QUIET[1] and \
        abs(mid) < QUIET[0] * self.width and abs(self.at(0.)[0] - mid) < QUIET[3] * self.width
    if min(p1, p2) > .5:
      self.width += .06 * (min(max(here[1] - here[2], 2.8), 4.4 if max(self.bare) > 10. else 3.9) - self.width)
    if max(p1, p2) < (.35 if self.middle is None or self.blind else .22):
      self.unseen += self.since
      self.blind += min(moved * .3, DIM[0] * step) if self.over and self.unseen < DIM[1] else moved * 1.2
      self.odd = []
      return done
    self.blind = self.unseen = 0.
    if min(p1, p2) > .22:
      at = (here[1] + here[2]) / 2
    else:
      at = here[1] - self.width / 2 if p1 > p2 else here[2] + self.width / 2
    w = np.array(probs) ** 2
    shape = sum(k * (np.interp(FIT, x, y) - h) for k, y, h in zip(w, lines, here, strict=True)) / w.sum()
    fit = np.polynomial.polynomial.polyfit(FIT / 50, shape, 3, w=1 / (1 + FIT / 25))
    # straight on from where it was measured last: a cubic turns back there
    end, turn = FIT[-1], np.polynomial.polynomial.polyder(fit)
    new = at + np.polynomial.polynomial.polyval(np.minimum(ALONG, end) / 50, fit) - fit[0]
    new += np.polynomial.polynomial.polyval(end / 50, turn) / 50 * np.maximum(ALONG - end, 0)
    whole = along(np.stack([ALONG, new], 1))
    if 1 < len(whole) < len(ALONG):
      k = np.searchsorted(ALONG, whole[-1, 0])
      new[k:] = new[k] + (new[k] - new[k - 1]) / (ALONG[k] - ALONG[k - 1]) * (ALONG[k:] - ALONG[k])
    if self.middle is None:
      self.middle = new
      return 0
    aside = float(np.interp(8., ALONG, new) - np.interp(8., ALONG, self.middle))
    n = round(aside / self.width)
    if abs(n) > 2:                                # that is another road, or none: once it says so again and again
      there = float(np.interp(8., ALONG, new))    # from the car, that may be driving away from the road it was on
      if lines is not self.looked:                # more than one picture is looked at by one of the model's answers
        self.odd = [v for v in self.odd if abs(v - there) < self.width] + [there]
      self.looked = lines
      if len(self.odd) < ODD:
        return None
      self.reset()
      self.middle = new
      return 0
    self.odd = []
    if self.over and not self.quiet and abs(float(np.interp(20., ALONG, new) - np.interp(0., ALONG, new)) / 20 - self.at(10.)[1]) < lean:
      off = new - self.middle - n * self.width      # from the nearest lane of those that there are
      by = float(np.interp(8., ALONG, off))
      far, sure = abs(by) / self.width, min(max((max(p1, p2) - .2) / .4, 0.), 1.)
      self.other = self.other + step if far > .2 and sure > .7 else 0.
      trust = 1. if self.other > OTHER[not self.said] else 0. if paint is not None else min(max(1.5 - 4 * far, 0.), 1.)
      share = .35 * sure * trust * (.25 if by * self.way > 0 else 1.)
      self.middle = self.middle + share * (by + .2 * (off - by))
      a, b = np.searchsorted(ALONG, (0., 10.))      # it bends as the model has it, and which way it runs beside us is known better from what it did
      bent = self.middle[a] + new - new[a] + (ALONG - ALONG[a]) * ((self.middle[b] - self.middle[a]) - (new[b] - new[a])) / (ALONG[b] - ALONG[a])
      self.middle = self.middle + (1 - math.exp(-3 * step)) * np.clip((ALONG - ALONG[b]) / 10, 0, 1) * (bent - self.middle)
      return done
    self.other = 0.
    if n and round((at - self.at(0.)[0]) / self.width) * n <= 0:
      n = 0                                       # only ahead it is another lane, not beside us: it runs another way than we had it
    if n:
      self.shift(n)
    off = abs(np.interp(50., ALONG, new - self.middle))     # the road begins to bend: along with it, not after it
    self.middle = self.middle + min(.35 + .25 * off, .8) * (new - self.middle)
    return done + n

  def painted(self, here, probs, found):
    """where the road is wide and worn the model has a lane of the usual width in it: its line is where one is painted"""
    none, most, least, sure = PAINTED
    found = [(d, v) for d, v, _ in found if v is not None]
    for n, side in ((1, 1), (2, -1)):
      by, line = [(d - here[n]) * side for d, _ in found], self.lines.get(n - 1)
      near = min((k for k, (_, v) in zip(by, found, strict=True) if none < k < most and v >= least and side * here[n] + k < self.rims[n - 1]), default=0.)
      if near and probs[n] < sure and min(map(abs, by)) > none and not (line and line.look and line.look[0] == 'dashed'):
        self.bare[n - 1] = min(self.bare[n - 1] + self.driven, 20.)
        if self.bare[n - 1] > 10.:
          here[n] += side * near
      else:
        self.bare[n - 1] = max(self.bare[n - 1] - 2 * self.driven, 0.)

  def recount(self, marks, n):
    """what is not square to the road is placed by where it is in the middle of the lane: that is n lanes farther to the left now"""
    for r in self.rows:
      if r.tilted:
        r.p = marks.world(*self.to(float(self.of(marks.ahead(r.p))[0, 0]) + r.skew * n * self.width, 0.))

  def at(self, x):
    """how far to the left it is there, and how much it goes to the left; straight on beyond its end"""
    slope = np.gradient(self.middle, ALONG)
    return np.interp(x, ALONG, self.middle) + slope[-1] * np.maximum(np.subtract(x, ALONG[-1]), 0), np.interp(x, ALONG, slope)

  def of(self, p):
    """car's frame -> along the way, to the left of it"""
    p = np.asarray(p, float).reshape(-1, 2)
    y, m = self.at(p[:, 0])
    x = p[:, 0] + m * (p[:, 1] - y) / (1 + m * m)
    y, m = self.at(x)
    return np.stack([x, (p[:, 1] - y - m * (p[:, 0] - x)) / np.sqrt(1 + m * m)], 1)

  def to(self, x, d):
    y, m = self.at(x)
    k = 1 / np.sqrt(1 + m * m)
    return np.stack([x - m * k * d, y + k * d], -1)

  def ways(self):
    """m along the way from beside the car to each of ALONG: more than straight ahead, where it bends"""
    way = np.append(0., np.cumsum(np.hypot(np.diff(ALONG), np.diff(self.middle))))
    return way - np.interp(0., ALONG, way)

  # ---- one look ----
  def follow(self, marks, x, lines, probs, edges, stds, moved):
    """the road itself, first; how many lanes to the left the car is now of where it was"""
    self.carry(marks)
    self.driven, lost = moved, self.lost
    self.rims = [abs(float(np.interp(0., x, e))) + CURB[0] + CURB[1] * float(s) if s < CURB[2] else math.inf for e, s in zip(edges, stds, strict=True)]
    n = self.measure(x, lines, probs, moved, self.changing(marks), marks.road.found, self.most(marks), getattr(marks, 'speed', 99.))
    if self.middle is None or n is None:
      return 0
    if (self.anew or lost and not self.lost) and hasattr(marks, 'beyond'):
      marks.beyond(self.anew)                     # there may be more lanes there, or fewer: only our own goes on, unless we have turned
      for k, line in self.lines.items():
        if k not in (0, 1):
          line.known, line.met, line.pairs, line.tried, line.twin = False, (-1e3, 1e3), 0, 0, min(line.twin, 1.)
    self.anew = False
    if self.over and not self.lost:
      self.straighten(marks, self.since)
    self.pose, self.gone = marks.pose.copy(), float(self.at(0.)[0])
    over = n
    if n:
      self.recount(marks, n)
      marks.road.changed(n)                       # the lane that we are in, before the lines are counted
    if getattr(marks, 'core', None) is not None:
      marks.road.sides.look(marks, x, lines, probs, edges, stds)
    self.road_lines(marks, x, probs, lines, edges, stds, marks.road, marks.time or 0., moved)
    self.before = any(not r.lost and -2 < marks.ahead(r.p)[0] < 40 for r in self.rows)
    if not self.lost:
      for n, (edge, line) in enumerate(zip(self.edges, self.last_lines(), strict=True)):
        p, end = self.of(np.stack([x, edges[n]], 1)), self.lines.get(self.span[n])
        edge.see(p[:, 0], p[:, 1] * (1 - 2 * n), float(stds[n]), line, end is not None and end.look[2] and self.span[n] in self.want)
    return over

  def straighten(self, marks, step):
    """While we may be changing lanes, the way the road runs is known from what the car did since, so it stays as wrong as it was at first:
    the lines painted on the road tell"""
    if getattr(marks, 'core', None) is None:
      return
    left, right = self.leaves()                   # the last line of the road goes aside where a lane begins or ends: the others tell, if there are any
    left, right = left or self.first == 0 and self.last > 1, right or self.last == 1 and self.first < 0
    out = np.arange(-(.3 if right and not left else 1.6) * self.width, (.3 if left and not right else 1.6) * self.width, .1)
    x, d = np.meshgrid(EVENLY, out, indexing='ij')
    paint = self.ground(marks, x, d)[..., 0]
    line = paint.copy()
    line[:, 4:] -= np.maximum(paint[:, :-4], 0)
    line[:, :-4] = np.minimum(line[:, :-4], paint[:, :-4] - np.maximum(paint[:, 4:], 0))
    line = np.clip(line, 0, .3)
    most = int(np.ceil(SLANTS[-1] * EVENLY[-1] / .1))
    at = np.arange(most, len(out) - most) + np.round(SLANTS[:, None] * EVENLY / .1).astype(int)[..., None]
    seen = line[np.arange(len(EVENLY))[:, None], at].mean(1)
    much = (seen ** 2).sum(1)
    n, none = int(much.argmax()), len(SLANTS) // 2
    if 0 < n < len(SLANTS) - 1 and much[n] > max(PLAIN * much[none], 1e-3):
      self.middle = self.middle + (1 - math.exp(-2 * step)) * SLANTS[n] * ALONG

  def last_lines(self):
    """m from the middle of the lane to the last line on the left and on the right, or to where the hatched ground beside it ends: of places ahead"""
    def beyond(n):
      last, more = self.line_on(n), self.span[0] < self.first if n == 0 else False
      return (lambda x: np.full(np.shape(x), self.side(self.span[0]) + self.off)) if more else lambda x: self.margins[n].reach(x, last(x))
    return beyond(0), beyond(1)

  def line_on(self, n):
    """the last line of the lanes that go our way, left or right: m from the middle of ours to it, of places ahead"""
    goes, wide = self.goes[n], self.width
    lanes = -self.first if n == 0 else self.last - 1
    return (lambda x: (goes.level(x) + .5) * wide) if goes else lambda x: np.full(np.shape(x), (lanes + .5) * wide)

  def ends_at(self, x):
    """the first and the last line there"""
    left, right = (g.most - int(np.round(g.level(x))) if g else 0 for g in self.goes)
    return (self.span[0] if self.span[0] < self.first else self.first + left), self.last - right, self.first + left

  @property
  def lost(self):
    """The way is not known any more. Before a crosswalk the lines end, but it does not."""
    return self.middle is not None and abs(self.at(0.)[1]) > LEFT or self.blind > (45 if self.crossroads.near else 30 if self.before else 14)

  def lanes(self, at):
    """left and right side of the lanes around, at places ahead"""
    if self.middle is None or self.lost:
      return None
    y = np.interp(at, ALONG, self.middle)
    return {k: (y + self.side(k), y + self.side(k + 1)) for k in range(max(self.first, -1), min(self.last, 2))}

  def look(self, marks):
    """and what is on it"""
    if self.middle is None:
      return
    if marks.core is not None:
      self.beside_it(marks)
    self.across(marks, [w for w in marks.crosswalks() if w['sure']])
    self.in_lanes(marks)
    self.standing(marks)
    self.crossroads.settle(self, marks)

  def beside_it(self, marks):
    """hatched ground, and lanes that begin or end"""
    road = marks.road
    for n, margin in enumerate(self.margins):
      goes = self.goes[n]
      known = road.sides.told[n]
      if goes and known is not None and known in (goes.a, goes.b):
        known = float(goes.level(4.))             # the lanes are counted farther ahead than that
      margin.look(lambda x, d: self.ground(marks, x, d), self.width, known, self.driven, self.line_on(n))

  def ground(self, marks, x, d):
    """what is painted that far along our way and to the left of it: how much, how yellow and how blue that is, and whether it was seen"""
    p = self.to(x, d)
    return marks.read(marks.world(*np.moveaxis(p, -1, 0))).reshape(*p.shape[:-1], 4)

  def side(self, place):
    return (.5 - place) * self.width

  def goes_over(self, road, marks, moved):
    """The places are those of the road where it is widest. first, last: as the lanes were counted; what comes out is with the lane that is only
    beyond the step, or only up to it"""
    for n, margin in enumerate(self.margins):
      was, new = self.goes[n], margin.step
      if was in margin.steps and was.sure and was.x1 > BEHIND and was.middle > -8:
        new = was                                 # one after the other
      known = road.sides.told[n]
      a, b, left = self.none[n] = *self.none[n][:2], self.none[n][2] - moved
      if new is not None:
        # it is behind us and there are no more lanes than before: it was none. And nobody drives through posts
        if known is not None and new.passed and known != new.b or new.b > new.a >= road.sides.fence[n]:
          self.none[n], new = (new.a, new.b, NOT_AGAIN), None
        elif new is not was and (known not in (None, new.a, new.b) or left > 0 and (new.a, new.b) == (a, b)):
          new = None
      if new is not was:
        self.exchange(n, was, new)
      self.goes[n] = new
      if new and known is None and new.middle < 0 and new.a < min(new.b, 2):      # our own line may be another one there already
        marks.lines[(1 - new.a, 2 + new.a)[n]].blank = 2
      if new and known is not None and new.middle < 0 and not new.passed:
        new.passed = True
        road.sides.passed(n, new.b)
        if new.a < min(new.b, 2):                 # the line that was the last one goes on beside the lane that has begun, another one is in its place
          k = (1 - new.a, 2 + new.a)[n]
          marks.lines[k].blank = 2
          marks.lines[k].shown.pop('color', None)
          if new.a == 0:
            road.sides.of(n, road.sides.tint)[0] = np.nan
          road.forget(k)

  def exchange(self, n, was, new):
    """another step, or none: the last line remains what it is, whichever it is counted as now"""
    def place(lanes):
      return -lanes if n == 0 else 1 + lanes
    if was:
      last, now = place(was.most), place(round(float(was.level(4.))))
      inner = self.lines.get(place(min(was.a, was.b)))
      if inner is not None:
        inner.begin = inner.end = None
      if now != last and last in self.lines:      # the narrower one is what remains
        self.lines[now] = self.renewed(self.lines.pop(last), inner)
        self.outward(n, now, -1)
      elif last in self.lines:
        self.lines[last].bends = None
    if new and new.b > new.a and (-self.first if n == 0 else self.last - 1) == new.a and place(new.a) in self.lines:
      last, inner = place(new.b), place(new.a)
      self.outward(n, inner, 1)
      self.lines[last] = self.renewed(self.lines[inner], None)
      self.lines[inner] = line = Line(('dashed', 'white', False))
      line.alpha, line.met = self.lines[last].alpha, self.lines[last].met
      self.lines[last].alpha = 0.

  def outward(self, n, last, by):
    """those for the other way are counted from the last of ours, that is one farther out now, or nearer"""
    if n == 0 and self.more:
      self.lines = {k - by if k < last else k: v for k, v in self.lines.items()}
      self.off = max(self.off - by * self.width, 0.)

  @staticmethod
  def renewed(line, instead):
    out = Line(line.look)
    out.met, out.known, out.seen, out.alpha = line.met, line.known, line.seen, instead.alpha if instead is not None else line.alpha
    out.twin, out.pairs, out.tried, out.rolled = line.twin, line.pairs, line.tried, line.rolled
    return out

  def road_lines(self, marks, x, probs, lines, edges, stds, road, now, moved):
    seen, sure = {}, set()
    self.goes_over(road, marks, moved)
    left, right = road.sides.told
    for k in range(-MOST_BESIDE, MOST_BESIDE + 2):
      look = road.sides.line(k)
      if look and k not in (0, 1):
        seen[k] = look
    for n, line in enumerate(marks.lines):
      d = self.of([(8., np.interp(8., x, lines[n]))])[0, 1]
      if probs[n] > (.4 if n in (0, 3) else .2) and abs(d - self.side(n - 1)) < .35 * self.width:
        look = marks.lane(line)
        if look:
          more = road.sides.line(n - 1)           # blue is hard to see from close by, and the next lanes' lines are too far to the side for it
          if more and look[1] == 'white' and more[1] in (('blue',) if n in (1, 2) else ('blue', 'yellow')):
            look = (more if more[1] == 'blue' else (look[0], more[1]))
          seen[n - 1] = look
          if marks.sure(line, look[0]):
            sure.add(n - 1)
        else:
          seen.setdefault(n - 1, None)
    first, last = -(left or 0), 1 + (right or 0)
    # not sure how many: those that are seen, without a gap, and then those seen just now, while it stands above all. Nobody goes on in our
    # direction beyond a yellow one
    ends = {k for k, look in ({k: v.look for k, v in self.lines.items() if v.known} | {k: v for k, v in seen.items() if v}).items() if look[1] == 'yellow'}
    stays = {k for k, v in self.lines.items() if k in self.want and self.stays(v, now, moved)}
    for there in (seen, stays):
      while left is None and first - 1 in there and first not in ends and not self.margins[0].begins(self.side(first)):
        first -= 1
      while right is None and last + 1 in there and last not in ends and not self.margins[1].begins(-self.side(last)):
        last += 1
    counted = [k for k in range(-MOST_BESIDE - 1, MOST_BESIDE + 3) if (left if k < 1 else right) is not None]
    for n, goes in enumerate(self.goes):
      if not goes:
        continue
      out, sign = (-goes.most, -1) if n == 0 else (1 + goes.most, 1)
      within = out - sign                         # the line that begins, or ends
      first, last = (out, last) if n == 0 else (first, out)
      wide = round(float(goes.level(8.))) == goes.most
      if not wide:                                # the last line is where that one is going to be
        look = seen.pop(within, None)
        seen.pop(out, None)
        if look:
          seen[out] = look
      for k in [k for k in seen if (k - out) * sign > 0]:
        del seen[k]
    self.first, self.last = first, last
    beside = [goes is not None and min(goes.a, goes.b) == 0 for goes in self.goes]
    ends = [self.of([(12., np.interp(12., x, e))])[0, 1] for e in edges]
    want, self.gilt = {}, set()
    for k in range(first, last + 1):
      line = self.lines.get(k)
      style, color = seen.get(k) or (line.look[:2] if line is not None and line.known else ('dashed' if first < k < last else 'solid', 'white'))
      # lanes in one direction have white lines between them. Our own one is seen best, though, unless a lane begins or ends beside it
      if k in counted and first < k < last and color == 'yellow' and (k not in (0, 1) or road.sides.pale(k) or beside[k]):
        color = 'white'
        if k not in (0, 1):                       # it is drawn, but that they are ours beyond it is not certain
          self.gilt.add(int(k > 0))
      ends_here = k in counted and k in (first, last)
      if style == 'dashed' and (ends_here or color == 'yellow'):
        style = 'solid'
      if color == 'yellow' and line is not None and (style == 'solid' or style == 'doubleSolid' and line.pairs > 3):      # what is seen of it close by lags
        two = line.twin > (1. if line.look[0] == 'doubleSolid' else 2. if line.other and line.other[0] == 'doubleSolid' else 3.)
        style = 'doubleSolid' if two else 'solid'
      want[k] = style, color, ends_here
    hatched = {k: margin.color for k, margin in ((first, self.margins[0]), (last, self.margins[1])) if margin.color}
    for k, color in hatched.items():
      want[k] = want[k][0], color, want[k][2]
    yellow = want[first][1] == 'yellow' and stds[0] < 1.
    margin, at = self.margins[0], np.arange(-4., 36., 2.)
    wide = margin.reach(at, self.side(first)) - self.side(first)
    apart = float(np.median(wide[wide > .3])) if (wide > .3).sum() > 5 else 0.
    self.off += (1 - math.exp(-max(moved, .1) / 12)) * (apart - self.off)
    room = (ends[0] - self.side(first) - self.off) / self.width if yellow else 0.
    quick = min(max(moved, .1) / 25, .3)
    self.oncoming += quick * (room - self.oncoming)
    self.facing += quick * (float(probs[0] > .4 or first - 1 in seen) - self.facing)
    if abs(self.oncoming - self.more) > .7:
      self.more = min(max(round(self.oncoming), 0), 4)
    more = self.more if yellow and self.facing > (.15 if first - 1 in self.want else .4) else 0      # else it is only a verge or a median
    if more:
      want[first] = (*want[first][:2], False)
      for k in range(1, more + 1):
        want[first - k] = 'solid' if k == more else 'dashed', 'white', k == more
    for k, end, std, sign in ((first - more, ends[0], stds[0], 1), (last, ends[1], stds[1], -1)):
      if (left if sign > 0 else right) is None:
        style, color, last_one = want[k]
        last_one = bool(last_one or std < .9 and sign * (end - self.side(k)) < .5 * self.width)
        want[k] = 'solid' if last_one and style == 'dashed' else style, color, last_one      # nobody goes over it: there is the curb
    self.span, self.want = (min(want), max(want)), set()
    for k, look in want.items():
      # not for being kept: that would be for good. The lane that we just went into has two lines, seen or not
      line, sign = self.lines.get(k), k in counted or k in seen or k < first or self.crossed and k in (0, 1)
      if line is None and sign:
        line = self.lines[k] = Line(look)
      if line is None:                            # neither the picture nor the model knows of one there
        continue
      if seen.get(k) and (k in sure or seen[k][0] in ('solid', 'doubleSolid') or seen[k][1] != 'white'):
        line.seen = now
      if seen.get(k) and not line.known:
        line.known = True
        if look[1] == seen[k][1]:                 # nothing was known of it until now
          line.look, line.other = look, None
      if k in counted or k in seen or k in hatched:
        line.hold(look, now, k in (0, 1) and marks.turning(k))
      if k in (0, 1) and line.look[1] == 'white' and marks.doubted(k):
        line.seen = -1e9                          # nobody is to be told to go over that one
      line.met = (now, 0.) if sign else (line.met[0], line.met[1] + moved)
      if self.stays(line, now):
        self.want.add(k)
    for k in range(first - more, first):          # beyond the hatched ground
      if k in self.lines:
        self.lines[k].bends = (0., 0., self.off, self.off) if self.off > .1 else None
    for n, goes in enumerate(self.goes):
      if goes:
        out, sign = (-goes.most, -1) if n == 0 else (1 + goes.most, 1)
        if out in self.lines:
          self.lines[out].bends = goes.x0, goes.x1, *(sign * (goes.most - v) * self.width for v in (goes.a, goes.b))
        if out - sign in self.lines:
          line, long = self.lines[out - sign], goes.x1 - goes.x0
          line.begin, line.end = (goes.x0 + OPENS * long, None) if goes.b > goes.a else (None, goes.x0 + (1 - OPENS) * long)

  @staticmethod
  def stays(line, now, moved=0.):
    return now - line.met[0] < KEEP[0] or line.met[1] + moved < KEEP[1]

  def across(self, marks, walks):
    """crosswalks and stop lines: from one side of the road to the other"""
    met = set()
    found = []
    for w in walks:
      p = np.array([b[1] for b in w['bars']])
      far = marks.ahead(p)
      q = self.of(far)
      m = float(np.interp(np.median(q[:, 0]), ALONG, np.gradient(self.middle, ALONG)))
      turn = (w['head'] - marks.pose[2] - math.atan(m) + math.pi / 2) % math.pi - math.pi / 2
      if abs(turn) > .6:                          # that of another road
        continue
      skew = float(np.polyfit(q[:, 1], q[:, 0], 1)[0]) if np.ptp(q[:, 1]) > 3 else 0.
      skew = min(max(skew, -.8), .8)
      at = float(np.median(q[:, 0] - skew * q[:, 1]))
      a, b = (q[:, 1].max(), q[:, 1].min())
      left, right, _ = self.ends_at(at)
      told = marks.road.sides.told
      left = left if told[0] is not None else min(left, round(.5 - a / self.width))
      right = right if told[1] is not None else max(right, round(.5 - b / self.width))
      found.append(['crosswalk', at, dict(even=w['even'], bars=len(p), length=4., skew=skew, color=w['bars'][0][4], left=left, right=right,
                                                 seen=p[[far[:, 0].argmin(), far[:, 0].argmax()]])])
    for _, p, heading, _, _, color in marks.stops():
      at = float(self.of(marks.ahead(p))[0, 0])
      if not any(k == 'crosswalk' and abs(at - a) < w['length'] / 2 + .6 for k, a, w in found):
        _, last, first = self.ends_at(at)
        found.append(['stopLine', at, dict(length=.45, skew=0., color=color, left=first, right=last, seen=np.array([p, p]))])
    for n, (kind, at, what) in enumerate(found):  # one crosswalk seen in two pieces
      for other in found[n + 1:]:
        if kind == other[0] == 'crosswalk' and abs(at - other[1]) < APART:
          (_, low), (_, high) = ends = sorted(((at, what), (other[1], other[2])), key=lambda v: v[0])
          pieces = ends[1][0] - ends[0][0] < (what['length'] + other[2]['length']) / 2 + 1
          at, a = ends[high['bars'] > low['bars'] * (1 if pieces else 2)]       # apart: the nearer one, unless it is but a bit of one
          sides = dict(left=min(low['left'], high['left']), right=max(low['right'], high['right'])) if pieces else {}
          other[1], other[2] = at, dict(a, **sides, even=a['even'] or bool(pieces) and (low['even'] or high['even']))
          found[n] = None
          break
    found = [f for f in found if f]
    for f in found:                               # the stop line keeps its usual distance to the crosswalk
      gaps = [a - w['length'] / 2 - f[1] for k, a, w in found if k == 'crosswalk' and 0 < a - w['length'] / 2 - f[1] < 6] if f[0] == 'stopLine' else []
      if gaps:
        f[1] += min(gaps) - min(max(min(gaps), 2.), 3.5)
    for kind, at, what in found:
      what.pop('bars', None)
      even = what.pop('even', True)
      old = [(abs(at - self.of(marks.ahead(r.p))[0, 0]), n) for n, r in enumerate(self.rows) if r.kind == kind and n not in met]
      gap, n = min(old, default=(99., -1))
      if gap > 3. and gap < APART and kind == 'crosswalk':       # never both: the new place once it holds, the old one until then
        met.add(n)
        self.rows[n].moved += even
        if self.rows[n].moved < 3:
          continue
        self.rows[n].lost = True
      if gap > 3.:
        if not even:                              # it only tells that one goes on that is known
          continue
        self.names += 1
        r = Row(self.names, marks.world(*self.to(at, 0.)), kind=kind, bad=0, good=1, tilted=abs(what['skew']) > .4, **what)
        self.rows.append(r)
        met.add(len(self.rows) - 1)
        continue
      met.add(n)
      r = self.rows[n]
      new = marks.world(*self.to(at, 0.))
      r.moved = 0
      r.p, r.seen = r.p + .3 * (new - r.p), what['seen']
      r.length += .3 * (what['length'] - r.length)
      r.color, r.skew, r.bad, r.lost = what['color'], r.skew + .15 * (what['skew'] - r.skew), 0, r.lost and r.bad == 0
      r.tilted = abs(r.skew) > (.27 if r.tilted else .4)
      r.good += 1
      r.left, r.right = min(what['left'], r.left), max(what['right'], r.right)
      told = marks.road.sides.told
      r.left, r.right = what['left'] if told[0] is not None else r.left, what['right'] if told[1] is not None else r.right
    if any(self.rows[n].kind == 'crosswalk' for n in met):
      self.blind = min(self.blind, 20.)           # it is still there, and so is the road
    walks = sorted((r for r in self.rows if r.kind == 'crosswalk'), key=lambda r: -r.good)
    for n, r in enumerate(walks):                 # the same one again
      r.lost = r.lost or any(not v.lost and np.hypot(*(v.p - r.p)) < APART for v in walks[:n])
    for n, r in enumerate(self.rows):
      if n not in met and 10 < marks.ahead(r.seen)[0, 0] and marks.ahead(r.seen)[1, 0] < 26:
        r.bad += 1
        r.lost = r.lost or r.bad > 4

  def in_lanes(self, marks):
    """arrows and diamonds: in the middle of their lane, of one size"""
    met = set()
    for b in sorted((b for b in marks.things if b.shape is not None and b.hits > 1), key=lambda b: -b.hits * b.shape[2]):
      x, d = self.of(marks.ahead(b.p))[0]
      lane = round(d / self.width)
      if abs(d - lane * self.width) > .33 * self.width or not self.first <= -lane < self.last:
        continue
      if any(a.lane == lane and abs(self.of(marks.ahead(a.p))[0, 0] - x) < 7 and a.thing != b.name for a in self.arrows):
        continue
      a = next((a for a in self.arrows if a.thing == b.name), None)
      if a is None:
        a = Row(b.name, b.p, kind=b.kind, thing=b.name, lane=lane, votes=defaultdict(float), shape=b.shape[0])
        self.arrows.append(a)
      a.p, a.lane, a.lost = b.p, lane, False
      a.votes[b.shape[0]] += b.shape[2] * (1 + b.hits / 4)
      best = max(a.votes, key=a.votes.get)
      if a.votes[best] > 1.3 * a.votes[a.shape]:
        a.shape, a.kind = best, b.kind
      met.add(a.name)
    alive = {b.name for b in marks.things if b.shape is not None}
    for a in self.arrows:
      a.lost = a.lost or a.name not in met and a.thing not in alive and marks.ahead(a.p)[0] > 4

  def standing(self, marks):
    """posts: in one row along their line"""
    posts = [b for b in marks.posts.posts if b.alpha > 0 and (b.red > .25 or marks.light > 25)]
    self.stand = []
    if not posts:
      return
    q = self.of(marks.ahead(np.array([b.p for b in posts])))
    place = .5 - q[:, 1] / self.width
    near = np.round(place).astype(int)
    off = (place - near) * self.width
    low, high = self.span[0] - 1.2 / self.width, self.span[1] + 1.2 / self.width
    rows, order = [], np.argsort(q[:, 0])
    red = np.array([b.red > .3 for b in posts]) & (np.abs(q[:, 1]) < BESIDE)
    told = red.copy()
    for left in (True, False):                    # orange ones in a row are at the same line all of them, and there whether it is known or not
      row = [n for n in order if red[n] and (q[n, 1] > 0) == left]
      row = [n for n in row if abs(q[n, 1] - np.median(q[row, 1])) < 1.2]
      if len(row) < 2:
        continue
      k = round(float(np.median(place[row])))
      if self.span[0] <= k <= self.span[1] or len(row) >= 3 and np.ptp(q[row, 0]) > 4:
        off[row] = (place[row] - k) * self.width
        apart = [row[0]]
        for n in row[1:]:                         # and nobody plants them so close
          if q[n, 0] - q[apart[-1], 0] > 1.2:
            apart.append(n)
        rows.append((k, apart))
        red[row] = False
    for k in sorted(set(near)):
      rows.append((k, [n for n in order if near[n] == k and abs(off[n]) < .9 and low < place[n] < high and not (told[n] and not red[n])]))
    for k, row in rows:
      if not row:
        continue
      if len(row) > 1:
        aside = float(np.clip(np.median(off[row]), -.4, .4))
        self.beside[k] = self.beside.get(k, aside) + .15 * (aside - self.beside.get(k, aside))
      aside = self.beside.get(k, float(np.clip(off[row[0]], -.4, .4)))
      tall, striped = float(np.median([posts[n].high for n in row])), np.mean([posts[n].red > .25 for n in row]) >= .5
      gaps = np.diff(q[row, 0])
      usual = float(np.median(gaps)) if len(gaps) >= 3 else 0.
      for n, after in zip(row, [*row[1:], None], strict=True):
        self.stand.append((posts[n].name, posts[n].p, k, aside, tall, striped))
        holes = round((q[after, 0] - q[n, 0]) / usual) if after is not None and 1.5 < usual < 15 else 1
        for j in range(1, holes if holes < 4 else 1):      # one was missed between them
          self.stand.append((number(posts[n].name, j), posts[n].p + (posts[after].p - posts[n].p) * j / holes, k, aside, tall, striped))

  # ---- what a screen gets ----
  def tell(self, marks):
    """lines, middle, places without lines, marks, posts; y right positive"""
    self.carry(marks)
    now = marks.time or 0.
    step = min(max(now - self.time, 0.), .5) if self.time is not None else 0.
    self.time = now
    if self.middle is None:
      return dict(self.crossroads.tell(self, marks, step, None)[0], lines=[], center=[], open=[], marks=[], posts=[], laneWidth=0.)
    if self.lost and self.on <= 0:
      self.reset()
      return self.tell(marks)
    up, down = step / .4, step / .5
    self.on = max(self.on - down, 0.) if self.lost or not (self.want or self.rows or self.arrows) else min(self.on + up, 1.)
    for k in list(self.lines):
      line = self.lines[k]
      line.alpha = min(line.alpha + up, 1.) if k in self.want else line.alpha - down
      if line.alpha <= 0 and k not in self.want:
        del self.lines[k]
    lines = [dict(place=k, style=v.look[0], color=v.look[1], alpha=round(max(v.alpha, 0.) * self.on, 3), edge=v.look[2],
                  seen=0 <= now - v.seen < SEEN, **v.told())
             for k, v in sorted(self.lines.items())]
    marked, free = [], []
    for r in [*self.rows, *self.arrows]:
      r.alpha = r.alpha - down if r.lost else min(r.alpha + up, 1.)
    behind = marks.ahead
    self.rows = [r for r in self.rows if r.alpha > 0 and behind(r.p)[0] > -20]
    self.arrows = [r for r in self.arrows if r.alpha > 0 and behind(r.p)[0] > -20]
    for r in self.rows:
      x = float(self.of(marks.ahead(r.p))[0, 0])
      if x > LAST:
        continue
      alpha = round(r.alpha * self.on, 3)
      if r.kind == 'stopLine':
        a, b = self.side(r.left), self.side(r.right)
        self.outline(marked, number(r.kind, r.name), r.kind, r.color, alpha, x, [(-.22, a), (-.22, b), (.22, b), (.22, a)])
        continue
      free += [round(x - r.length / 2 - .5, 2), round(x + r.length / 2 + .5, 2)]
      left, right = ((k - r.first) * self.width / PITCH for k in (r.left, r.right))
      for n in range(math.ceil(left - .25), math.floor(right + .25)):
        d = self.side(r.first) - (n + .5) * PITCH        # the same bars, however many lanes it has
        a, b, h = d + PITCH / 4, d - PITCH / 4, r.length / 2
        self.outline(marked, number(r.kind, r.name, n), r.kind, r.color, alpha, x + r.skew * d * r.tilted, [(-h, a), (-h, b), (h, b), (h, a)])
    at = {id(a): float(self.of(marks.ahead(a.p))[0, 0]) for a in self.arrows}
    for a in self.arrows:
      beside = [v for v in at.values() if abs(v - at[id(a)]) < 3]      # those of the lanes side by side in one row
      x = sum(beside) / len(beside)
      if x < LAST:
        for k, ring in enumerate(outlines(a.shape)):
          self.outline(marked, number('arrow', a.name, k), a.kind, 'white', round(a.alpha * self.on, 3), x, ring + (0., a.lane * self.width))
    for n, margin in enumerate(self.margins):
      margin.tell(self.line_on(n), step)
      last = self.lines.get(self.first if n == 0 else self.last)
      color = margin.color or (last.look[1] if last is not None and last.look[1] != 'blue' else 'white')
      names, alphas, rings = margin.pieces()
      at = (self.to(rings[..., 0].ravel(), rings[..., 1].ravel() * margin.sign) * (1, -1)).round(3).reshape(-1, 8).tolist()
      marked += [dict(id=number('hatch', n, *name), kind='hatch', color=color, alpha=round(float(alpha) * self.on, 3), xy=xy)
                 for name, alpha, xy in zip(names, alphas, at, strict=True) if alpha > .02]
    posts = self.row_posts(marks, step)
    kerbs = [edge.tell(ALONG, line, step) for edge, line in zip(self.edges, self.last_lines(), strict=True)]
    told, without = self.crossroads.tell(self, marks, step, kerbs)
    if self.on <= 0:                              # the screens draw the model's lines then
      return dict(sides=told['sides'], roadEnd=told['roadEnd'], lines=[], center=[], open=[], marks=[], posts=[], laneWidth=0.)
    free = joined(free + without)
    for name, (far, alpha) in zip(('leftEdge', 'rightEdge'), kerbs, strict=True):
      told |= {name: far.round(3).tolist(), name + 'Alpha': (alpha * self.on).round(3).tolist()}
    return dict(told, lines=lines, laneWidth=round(self.width, 3), center=np.column_stack([ALONG, -self.middle]).round(3).ravel().tolist(), open=free,
                marks=marked, posts=posts)

  def outline(self, out, name, kind, color, alpha, x, ring):
    ring = np.asarray(ring, float)
    p = self.to(x + ring[:, 0], ring[:, 1])
    out.append(dict(id=name, kind=kind, color=color, alpha=alpha, xy=(p * (1, -1)).round(3).ravel().tolist()))

  def row_posts(self, marks, step):
    now = {v[0]: v for v in self.stand}
    for name, v in now.items():
      self.posts[name] = [*v[1:], min((self.posts[name][-1] if name in self.posts else 0.) + step / .4, 1.)]
    out = []
    for name, (p, k, aside, tall, striped, alpha) in list(self.posts.items()):
      if name not in now:
        alpha -= step / .4
        self.posts[name][-1] = alpha
      x = float(self.of(marks.ahead(p))[0, 0])
      if alpha <= 0 or x < -15:
        del self.posts[name]
        continue
      if x < LAST:
        q = self.to(x, self.side(k) - aside)
        out.append(dict(id=name, x=round(float(q[0]), 3), y=round(-float(q[1]), 3), height=round(min(max(tall, .6), 1.), 2),
                        alpha=round(alpha * self.on, 3), striped=bool(striped)))
    return out
