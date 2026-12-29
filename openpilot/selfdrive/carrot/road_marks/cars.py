"""Where the cars, motorcycles and people stand that a small network has found in a picture of the road camera (tools/jetlink/hud_cars.py):
boxes in the picture become places on the road. Drawing only.

One camera sees no distance. What tells it is where the box ends at its foot (the camera's height is known, but a nod of the car by a
third of a degree is worth 25 % at 60 m) and how large it is (a car is about 1.9 m wide). Each is taken as far as it can be trusted.
Against the front radar of a Traverse, 12 minutes: 4 % off up to 20 m, 6 % up to 40 m, 11 % beyond.
Nor does one picture tell which way he drives. So every new one is followed as three at once: one who goes our way, one who stands and one who
comes toward us; where the center line is says which of them is likely, and what he then does decides.
"""
import math

import numpy as np

from openpilot.selfdrive.carrot.road_marks.calm import beside

# length, width, height; how much the size of one differs from it (as a part of it)
SIZES = {'car': (4.6, 2., 1.6, .07), 'truck': (7., 2.35, 2.9, .16), 'moto': (2., .85, 1.7, .10), 'ped': (.5, .65, 1.75, .10)}
KINDS = tuple(SIZES)
BUS = 11.5, 2.5, 3.2, .1      # a truck or one of these: from the side it matters
VEHICLES = 'car', 'truck'
NOD = .003           # rad that the camera may look higher or lower than it is told
LOW = .002           # rad by which boxes end lower than who is in them
STEEP = .03          # and that the road may lie lower or higher ahead, as the driving model has it: mostly it is our car that nods
EDGE = 4.            # px from the picture's edge: a box that ends there is cut off
NEAR, FAR, ASIDE = 1.5, 120., 25.  # m
TOLD = 95.           # m: whoever is farther off is followed, but too little is known of him
OTHERS = 3.          # m/s by which the others may drive faster or slower than we do, for a start
NEW, OLD = .45, .25  # how sure the network must be of one that is new, or was there before
TELLS, PERSON = 2, 3  # looks in which one was found before it is told; a person: the network takes posts for some at times
CAR = 130.           # and how badly a vehicle: real ones up to 90, our own hood and what it mirrors 340 to 420
LOWER = .18          # rad below the horizon where a vehicle may begin at most: its roof is about as high as the camera (.12). Our hood: .24
SUDDEN = 22.         # m: whoever is there all at once, nearer than that, was not seen to come: a wall of glass, the mouth of a tunnel
SUDDEN_LOOKS = {'truck': 10, 'car': 3}
POST = 42.           # how badly one may fit who is as tall as a person: real ones 3 to 35, bollards and the ends of guard rails 47 to 135
GONE = .7            # s not found until it is forgotten
APART = .25          # of the distance, within that two boxes in one direction may be the same one
COMMON = .2          # of two boxes one after the other: the same one, however fast he crosses
BACK = 3.            # m that are added to his place while it is looked for: one beside us begins behind the camera
SURE, DECIDED = .85, .97      # how likely it must be which way he faces, before he is told; and before nothing else is thought of any more
STAYS = .93          # and after he was told, before the other way is told
AGREE = 1.           # how much those who drive where he does tell of him
LATER = .2           # how much of what is thought of it now goes in at each look
MOVES = 2.5, .025    # m/s, and more of it for each m that he is away: less may be nothing
LEAP = 3.              # times as far as he may seem to be off his place: he is somewhere else
TURNS_S = .5         # who goes the other way for so long has turned round


def corners(size):
  """of a box on the road, its near end at 0: 8 x 3, x ahead, y left, z up"""
  length, width, height = size
  return np.array([(a * length, b * width, c * height) for a in (0, 1) for b in (-.5, .5) for c in (0, 1)])


class Camera:
  """view_from_road: 3 x 4 (get_view_frame_from_road_frame); the road's frame here: x ahead, y left, z up from the road under the camera"""
  def __init__(self, view_from_road, focal, width, height):
    self.turn, self.shift, self.focal, self.width, self.height = view_from_road[:, :3], view_from_road[:, 3], focal, width, height

  def see(self, points):
    return self.pixels(points @ self.turn.T + self.shift)

  def pixels(self, seen):
    return seen[..., :2] / np.maximum(seen[..., 2:], .3) * self.focal + (self.width / 2, self.height / 2)

  def foot(self, u, v):
    """where the ray through this pixel meets the road, (x, y), far ahead when it does not"""
    ray = np.stack([(u - self.width / 2) / self.focal, (v - self.height / 2) / self.focal, np.ones_like(u)], -1) @ self.turn
    up = -float(self.turn.T[2] @ self.shift)
    x = np.where(ray[:, 2] < -1e-3, up / np.minimum(ray[:, 2], -1e-3) * -ray[:, 0], FAR)
    x = np.clip(x, NEAR, FAR)
    return x, x * ray[:, 1] / np.maximum(ray[:, 0], .1)


SIDES = np.array([(0, 2), (0, 4), (2, 6), (4, 6), (1, 3), (1, 5), (3, 7), (5, 7)])  # the lines of the box, below and above


def _span(camera, points, cut):
  """left, top, right, bottom of what can be seen of boxes with these corners; cut: some of them go on beyond the picture's sides"""
  seen = points @ camera.turn.T + camera.shift
  if not cut:
    seen = camera.pixels(seen)
    return np.concatenate([seen.min(1), seen.max(1)], 1)
  a, b = seen[:, SIDES[:, 0]], seen[:, SIDES[:, 1]]
  half = camera.width / 2 / camera.focal
  start, end = np.zeros(a.shape[:2]), np.ones(a.shape[:2])
  for off in ((0., 0., 1., -.3), (1., 0., half, 0.), (-1., 0., half, 0.)):
    p, q = a @ off[:3] + off[3], b @ off[:3] + off[3]
    at = p / np.where(np.abs(p - q) < 1e-9, 1e-9, p - q)
    start = np.where(p < 0, np.where(q < 0, 2., np.maximum(start, at)), start)
    end = np.where(q < 0, np.where(p < 0, -1., np.minimum(end, at)), end)
  there = start < end
  ends = np.concatenate([a + (b - a) * start[..., None], a + (b - a) * end[..., None]], 1)
  seen, there = camera.pixels(ends), np.concatenate([there, there], 1)[..., None]
  all_ = camera.pixels(points @ camera.turn.T + camera.shift)
  none = ~there.any(1)
  low, high = np.where(there, seen, np.inf).min(1), np.where(there, seen, -np.inf).max(1)
  return np.concatenate([np.where(none, all_.min(1), low), np.where(none, all_.max(1), high)], 1)


def hidden(boxes):
  """which sides (left, top, right, bottom) of each box are where somebody nearer begins, who stands before him: n x 4"""
  n = len(boxes)
  out = np.zeros((n, 4), bool)
  if n < 2:
    return out
  left, top, right, bottom = (boxes[:, k] for k in range(4))
  a, b = np.arange(n)[:, None], np.arange(n)[None]      # is a behind b?
  high = np.minimum(bottom[a], bottom[b]) - np.maximum(top[a], top[b])
  room = 3. + .06 * (right - left)[a]
  behind = (a != b) & (bottom[b] > bottom[a] + 2) & (high > .4 * (bottom - top)[a])
  out[:, 0] = (behind & (left[b] <= left[a]) & (left[a] <= right[b] + room)).any(1)
  out[:, 2] = (behind & (right[b] >= right[a]) & (right[a] >= left[b] - room)).any(1)
  wide = np.minimum(right[a], right[b]) - np.maximum(left[a], left[b])
  out[:, 3] = ((a != b) & (bottom[b] > bottom[a] + 2) & (top[b] < bottom[a]) & (wide > .5 * (right - left)[a])).any(1)
  out[out[:, 0] & out[:, 2], ::2] = False                # then it tells more than nothing
  return out


def fit(camera, boxes, sizes, spread, headings, covered=None, lower=None):
  """boxes: n x 4 in pixels; sizes: n x 3; spread: n; headings: n, to the left; covered: hidden(); lower: n, rad by which the road lies lower
  there. Returns x, y of the near end's middle, how well it fits
  (the less the better) and how sure x is (as a part of it)."""
  boxes = np.asarray(boxes, float)
  lower = np.zeros(len(boxes)) if lower is None else lower
  covered = np.zeros((len(boxes), 4), bool) if covered is None else covered
  cut = (boxes[:, 0] <= EDGE) | (boxes[:, 2] >= camera.width - EDGE)
  if cut.any() and not cut.all():
    out = [np.empty(len(boxes)) for _ in range(4)]
    for some in (cut, ~cut):
      for whole, part in zip(out, fit(camera, boxes[some], np.asarray(sizes)[some], np.asarray(spread)[some], np.asarray(headings)[some],
                                         covered[some], lower[some]), strict=True):
        whole[some] = part
    return tuple(out)
  n, cut = len(boxes), bool(cut.any())
  shape = np.stack([corners(size) for size in sizes])
  turn = np.stack([np.stack([np.cos(headings), -np.sin(headings)], -1), np.stack([np.sin(headings), np.cos(headings)], -1)], 1)
  shape[..., :2] = np.einsum('nij,nkj->nki', turn, shape[..., :2])
  wide, high = boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1]
  known = ~covered & np.stack([boxes[:, 0] > EDGE, boxes[:, 1] > EDGE, boxes[:, 2] < camera.width - EDGE, boxes[:, 3] < camera.height - EDGE], 1)
  sure = known / np.stack([1.5 + .03 * wide, 1.5 + .04 * high, 1.5 + .03 * wide, 1.5 + .03 * high], 1)

  def off(p):
    size = np.exp(p[:, 2, None, None])
    at = np.stack([np.exp(p[:, 0]) - BACK, p[:, 1], np.zeros(n)], -1)
    told = _span(camera, shape * size + at[:, None], cut)
    told[:, 1::2] += (camera.focal * (lower + p[:, 3]))[:, None]
    return np.concatenate([(told - boxes) * sure, (p[:, 2] / spread)[:, None], (p[:, 3] / NOD)[:, None]], 1)

  x, y = camera.foot((boxes[:, 0] + boxes[:, 2]) / 2, boxes[:, 3] - camera.focal * lower)
  p = np.stack([np.log(x + BACK), y, np.zeros(n), np.zeros(n)], 1)
  steps = np.array([.01, .02, .005, .0003])
  for _ in range(9 if cut else 7):
    here = off(p)
    slope = np.stack([(off(p + steps * (np.arange(4) == i)) - here) / steps[i] for i in range(4)], -1)
    square = np.einsum('nki,nkj->nij', slope, slope) + 1e-6 * np.eye(4)
    step = -np.linalg.solve(square, np.einsum('nki,nk->ni', slope, here)[..., None])[..., 0]
    p = p + np.clip(step, (-.4, -4., -.2, -.01), (.4, 4., .2, .01))
    p[:, 0] = np.clip(p[:, 0], math.log(BACK - 1.5), math.log(2 * FAR))
  x = np.exp(p[:, 0]) - BACK
  return x, p[:, 1], (off(p) ** 2).sum(1), np.sqrt(np.linalg.inv(square)[:, 0, 0]) * (x + BACK) / np.maximum(x, NEAR)


class Axis:
  """how sure it is of a place and a speed along one axis"""
  def __init__(self, place, speed):
    self.a, self.b, self.c = place ** 2, 0., speed ** 2

  def wait(self, dt, push):
    self.a += dt * (2 * self.b + dt * self.c) + push * dt ** 3 / 3
    self.b += dt * self.c + push * dt * dt / 2
    self.c += push * dt

  def take(self, noise):
    """what of a difference goes into the place and into the speed"""
    s = self.a + noise ** 2
    k, m = self.a / s, self.b / s
    self.c -= m * self.b
    self.b *= 1 - k
    self.a *= 1 - k
    return k, m


class Guess:
  """He is there and drives so; how likely that is, among the other guesses about him"""
  def __init__(self, way, chance, x, y, vx, vy, along, across):
    self.way, self.chance = way, chance                   # 1: our way, -1: toward us, 0: he stands
    self.x, self.y, self.vx, self.vy = x, y, vx, vy       # on the ground
    self.along, self.across = along, across


class One:
  def __init__(self, number, t, guesses):
    self.id, self.t, self.seen, self.hits = number, t, t, 0
    self.guesses, self.told = guesses, 0       # which way he was told to face, 0: not yet
    self.votes = dict.fromkeys(KINDS, 0.)
    self.kind, self.box, self.beside = 'car', None, 0.
    self.crosses = False      # our way
    self.sure = 0.       # how sure it was when he was told
    self.first = 0.      # how far off he was when he was found
    self.x, self.off = 0., None      # how far off, and how far to the left of our way
    self.there = .5      # how likely it is that somebody there faces us, whoever he is
    self.toward, self.moved = .5, False      # how likely it is, as he stands, that he faces us; whether he was seen to drive

  @property
  def best(self):
    return max(self.guesses, key=lambda guess: guess.chance)

  def faces(self, aheads):
    """1: the way we go, -1: toward us; and how likely. aheads: the guesses' speeds along our way"""
    toward = whole = 0.
    for guess, ahead in zip(self.guesses, aheads, strict=True):
      back = self.toward if not guess.way else .5 - .5 * math.erf(ahead / math.sqrt(2 * guess.along.c))      # it may have learned another way
      toward, whole = toward + guess.chance * back, whole + guess.chance
    toward /= whole
    if len(self.guesses) > 1:        # how he came nearer says only so much against what is known of the road there
      known, most = self.there / (1 - self.there), (1 - _least(self.x)) / _least(self.x)
      odds = min(known * most, max(known / most, toward / max(1e-9, 1 - toward)))
      toward = odds / (1 + odds)
    return (-1, toward) if toward > .5 else (1, 1 - toward)


def _least(x):
  """how likely it is at least that he drives the other way than it seems: from afar it is hard to tell how fast he comes nearer"""
  return .005 + .0015 * max(0., x - 20)


def border(road):
  """road: what RoadMarks tells (a dict): where the lanes of the others begin, to the left of ours: x, y (left positive), or None"""
  middle, wide, lines = road.get('center') or (), road.get('laneWidth') or 0., road.get('lines') or ()
  if len(middle) < 4 or not wide:
    return None
  yellow = [line for line in lines if line['color'] == 'yellow' and line['place'] <= 0]
  line = max(yellow, key=lambda line: line['place']) if yellow else {'place': 1 - road['laneIndex'], 'alpha': 1.} if road.get('laneIndex') else None
  if line is None:
    return None
  at = np.asarray(middle, float).reshape(-1, 2)
  return at[:, 0], -beside(line, wide, at[:, 0])[0] - at[:, 1]


def lower(x, heights, sure):
  """x: places ahead; heights: of our two lines there, as the driving model has them, down positive; sure: how sure it is of either. Returns 2 x n:
  how much lower the road lies there than under us, or None"""
  x, heights, sure = np.asarray(x, float), np.asarray(heights, float), np.asarray(sure, float) + .01
  if heights.shape != (len(sure), len(x)) or not np.isfinite(heights).all() or not (np.abs(heights) < 100).all():
    return None
  height = (heights * sure[:, None]).sum(0) / sure.sum()
  return np.array([x, height - height[0]])


def _common(a, b, shift):
  """how much two boxes have in common, of all that they cover; shift: px to the right by which b is seen now, as our car has turned"""
  if b is None:
    return 0.
  wide, high = min(a[2], b[2] + shift) - max(a[0], b[0] + shift), min(a[3], b[3]) - max(a[1], b[1])
  both = max(0., wide) * max(0., high)
  return both / max(1., (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - both)


class Cars:
  """One picture after the other: who is there, by an own number each."""
  def __init__(self):
    self.all, self.count = [], 0
    self.t, self.pose = None, (0., 0., 0.)  # where our car is on the ground, and which way it looks (to the left)
    self.met = {}        # how far to the left those who went our way (1) and toward us (-1) were, when, and how we looked then

  def _move(self, t, speed, turn):
    dt = 0. if self.t is None else t - self.t
    if not 0 <= dt < 1:
      self.all, self.met, dt = [], {}, 0.
    x, y, way = self.pose
    middle = way + turn * dt / 2
    self.t, self.pose = t, (x + speed * dt * math.cos(middle), y + speed * dt * math.sin(middle), way + turn * dt)

  def _ground(self, x, y):
    c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
    return x * c - y * s, x * s + y * c

  def _sight(self, x, y):
    c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
    return x * c + y * s, y * c - x * s

  def see(self, t, found, camera, speed, turn, way=None, edge=None, hill=None):
    """found: [(kind, how sure, left, top, right, bottom)] in the camera's pixels; speed, turn: ours, m/s and rad/s to the left; way: 2 x n,
    where the road goes; edge: border(); hill: lower(). Returns [{id, kind, x, y (right), speed, across, faces}], the near ends of those that were found now,
    how fast they go along our way and across it to the right, and which way they face (1: ours, -1: toward us, 0: across)."""
    late = 0. if self.t is None else t - self.t
    self._move(t, speed, turn)
    self.all = [one for one in self.all if t - one.seen < (GONE if one.hits >= TELLS else .3)]
    found = [one for one in found if one[1] >= OLD and one[0] in SIZES and one[4] - one[2] > 3 and one[5] - one[3] > 3]
    horizon = float(camera.see(np.array([1e4, 0., 0.]))[1])
    found = [one for one in found if one[0] not in VEHICLES or one[3] < horizon + LOWER * camera.focal]
    looks = self._places(found, camera, way, hill) if found else []
    real = [i for i, look in enumerate(looks) if (look['ped'][2] < POST if 'ped' in look else min(place[2] for place in look.values()) < CAR)]
    found, looks = [found[i] for i in real], [looks[i] for i in real]
    pairs = []
    for i, look in enumerate(looks):
      for one in self.all:
        if (one.kind in VEHICLES) != ('car' in look) or 'car' not in look and one.kind not in look:
          continue
        x, y = look[one.kind][:2]
        dt = t - one.t
        near = math.inf, math.inf
        for guess in one.guesses:              # as he would be there if this one is right
          ex, ey = self._sight(guess.x + guess.vx * dt - self.pose[0], guess.y + guess.vy * dt - self.pose[1])
          across = self._sight(guess.vx, guess.vy)[1]
          aside = abs(y - ey * max(x, 1.) / max(ex, 1.)) / (1. + .02 * abs(x) + abs(across) * dt)
          far = abs(math.log(max(x, 1.) / max(ex, 1.))) / (APART + (3. + math.sqrt(guess.along.c) * dt) / max(x, 1.))
          near = min(near, (aside, far), key=lambda v: max(v))
        aside, far = near
        common = _common(found[i][2:6], one.box, camera.focal * turn * dt) if dt < 2.5 * late and far < 2 else 0.
        if aside < 1 and far < 1 or common > COMMON:
          pairs.append((min(aside + far, 2.) - 2 * common, i, one))
    met, taken = {}, set()
    for _cost, i, one in sorted(pairs, key=lambda pair: pair[0]):
      if i not in met and one.id not in taken:
        met[i] = one
        taken.add(one.id)
    out = []
    for i, look in enumerate(looks):
      one = met.get(i)
      if one is None:
        if found[i][1] < NEW:
          continue
        x, y, _cost, _sure, side = min(look.values(), key=lambda place: place[2])
        one = self._new(t, x, y, 'ped' in look, side, speed, way, edge)
      kind = found[i][0]
      for name in one.votes:
        one.votes[name] *= .9
      for name, (_x, _y, cost, *_more) in look.items():
        one.votes[name] += found[i][1] * (name == kind) + .5 * math.exp(-.25 * min(40., cost - min(place[2] for place in look.values())))
      best = max(look, key=one.votes.get)
      if one.kind not in look or one.votes[best] > 1.2 * one.votes[one.kind]:
        one.kind = best
      x, y, _cost, sure, side = look[one.kind]
      one.beside += .3 * (side - one.beside)
      self._learn(one, t, x, y, sure)
      one.box = found[i][2:6]
      best = one.best
      ahead, left = self._sight(best.vx, best.vy)
      if one.kind in VEHICLES:
        one.there = now = self._toward(t, x, y, way, edge, one)
        one.x, one.off = x, y - _beside(way, x)
      if not one.moved and one.kind in VEHICLES:  # what is known of the road may tell it, also later
        if len(one.guesses) > 1:
          for guess in one.guesses:
            if guess.way:
              guess.chance *= (now / one.toward if guess.way < 0 else (1 - now) / (1 - one.toward)) ** LATER
        one.toward += LATER * (now - one.toward)
      faces, likely = one.faces([self._sight(guess.vx, guess.vy)[0] for guess in one.guesses])
      if x < 60:
        self._remember(one, t, y - _beside(way, x), faces, ahead, left)
      least = PERSON if one.kind == 'ped' else SUDDEN_LOOKS.get(one.kind, TELLS) if one.first < SUDDEN else TELLS
      if one.hits < least or not (one.told or one.kind == 'ped' or likely > SURE or one.hits > 6):
        continue                                  # which way he drives is not clear yet
      if -2. < x < TOLD and abs(y) < ASIDE and sure < .4:
        if faces == one.told or not one.told or likely > (min(STAYS, max(SURE, one.sure)) if one.moved else SURE):
          one.sure = max(one.sure, likely) if faces == one.told else likely
          one.told = faces
        faces = one.told or faces
        if one.beside > .8 or one.beside > .5 and abs(left) > abs(ahead) + 1. + .02 * x or abs(left) > 2. * abs(ahead) + 3. + .04 * x:
          one.crosses = True
        elif abs(ahead) > abs(left) + 2. and one.beside < .5 or one.beside < .2:
          one.crosses = False
        if one.crosses or one.kind == 'ped':      # (also while he stands there)
          faces = 0
        out.append(dict(id=one.id, kind=one.kind, x=float(x), y=float(-y), speed=float(ahead), across=float(-left), faces=faces))
    return out

  def _new(self, t, x, y, walks, side, speed, way, edge):
    self.count += 1
    gx, gy = self._ground(x, y)
    place = self.pose[0] + gx, self.pose[1] + gy

    def guess(which, chance, ahead, spread, across=2.):
      vx, vy = self._ground(ahead, 0.)
      return Guess(which, chance, *place, vx, vy, Axis(.15 * abs(x) + 1, spread), Axis(.6, across))
    if walks:
      one = One(self.count, t, [guess(0, 1., 0., 2.)])
    elif side:                                    # he may drive as fast across our way as others along it
      one = One(self.count, t, [guess(0, 1., 0., 5., 8.)])
    else:
      toward = self._toward(t, x, y, way, edge)
      with_us, to_us = max(.8 * speed, 7.), -max(.8 * speed, 9.)
      one = One(self.count, t, [guess(1, .7 * (1 - toward), with_us, OTHERS), guess(0, .3, 0., 1.5), guess(-1, .7 * toward, to_us, OTHERS)])
      one.toward = one.there = toward
    one.first = x
    self.all.append(one)
    return one

  def _toward(self, t, x, y, way, edge, he=None):
    """how likely one who is there comes toward us, before he was seen to move"""
    # where the road bends, whoever is not quite as far off as he seems is in another lane
    off, room = y - _beside(way, x), .7 + .03 * abs(x) + .8 * abs(_beside(way, x) - _beside(way, .75 * x) / .75)
    likely = .01 + .83 / (1 + math.exp((7.5 - off) / 1.8))        # nothing is known: the more lanes away to the left, the likelier
    past = 0.
    if edge is not None:
      past = y - float(np.interp(x, *edge)) - _beside(way, x) + _beside(way, min(x, float(edge[0][-1])))
      likely = .01 + .93 / (1 + math.exp(-max(-20., min(20., past / (.5 * room)))))
    for faces, (at, when, heading) in self.met.items():        # others were there, and this is still the same road
      if t - when < 20 and abs(heading - self.pose[2]) < .5 and faces * (at - off) > -room:
        if faces > 0:
          likely = min(likely, .06)
        elif past > -.2 * room or at < off - past:             # he is not on our side of a border that they were beyond
          likely = max(likely, .92)
    whole = 1.
    for one in self.all:                                       # and so do those who are there now, as far off to the side and nearer
      if one is not he and one.told and one.off is not None and t - one.seen < 1. and one.x < x + 5. and not one.crosses:
        same = AGREE * math.exp(-((one.off - off) / 1.5) ** 2)
        likely, whole = likely + same * min(.95, max(.05, one.toward)), whole + same
    return likely / whole

  def _remember(self, one, t, off, faces, ahead, left):
    """how far to the left somebody still goes our way, and how far to the right somebody still comes toward us"""
    if len(one.guesses) > 1 or one.kind not in VEHICLES or one.hits < 6 or ahead * faces < 5. or abs(left) > .3 * abs(ahead) or faces < 0 and off < 2.:
      return
    other = self.met.get(-faces)
    if other is not None and faces * (off - other[0]) > -1.5:        # both cannot be: the newer one is right
      del self.met[-faces]
    old = self.met.get(faces)
    if old is None or t - old[1] > 20 or abs(old[2] - self.pose[2]) > .5 or faces * (off - old[0]) > -.5:
      self.met[faces] = off, t, self.pose[2]

  def _places(self, found, camera, way, hill):
    """for each one: {kind: (x, y, how well it fits, how sure, whether it is seen from the side)}, a vehicle as a car and as a truck, seen from
    behind or from the side"""
    rows = []
    boxes = np.array([one[2:6] for one in found], float)
    down = np.full(len(found), LOW)
    x, _y = camera.foot((boxes[:, 0] + boxes[:, 2]) / 2, boxes[:, 3] - camera.focal * LOW)
    if hill is not None:
      for _ in range(2):
        down = LOW + np.clip(np.interp(x, *hill) / np.maximum(x, 10.), -STEEP, STEEP)
        x, _y = camera.foot((boxes[:, 0] + boxes[:, 2]) / 2, boxes[:, 3] - camera.focal * down)
    if way is not None and way.shape[1] > 9:
      line = way[:, :1 + int(np.argmax(np.maximum.accumulate(way[0])))]
      ahead = np.clip(x + 2, 1., max(2., line[0, -1] - 1))
      headings = np.arctan2(np.interp(ahead + 1, *line) - np.interp(ahead - 1, *line), 2.)
    else:
      headings = np.zeros(len(found))
    for i, (kind, *_rest) in enumerate(found):
      for name in VEHICLES if kind in VEHICLES else (kind,):
        length, width, height, spread = SIZES[name]
        rows.append((i, name, (length, width, height), spread, headings[i]))
        if kind != 'ped':
          rows.append((i, name, (width, length, height), spread, headings[i]))  # across the road
        if name == kind == 'truck':
          rows.append((i, name, (BUS[1], BUS[0], BUS[2]), BUS[3], headings[i]))
    index = np.array([row[0] for row in rows])
    x, y, cost, sure = fit(camera, boxes[index], [row[2] for row in rows], np.array([row[3] for row in rows]), np.array([row[4] for row in rows]),
                           hidden(boxes)[index], down[index])
    out = [{} for _ in found]
    for k, (i, name, size, *_rest) in enumerate(rows):
      worse = 6. if size[1] > size[0] else 0.  # most drive along the road
      if name not in out[i] or cost[k] + worse < out[i][name][2]:
        out[i][name] = float(x[k]), float(y[k]), float(cost[k]) + worse, float(sure[k]), worse > 0
    self._behind(boxes, out)
    return out

  @staticmethod
  def _behind(boxes, out):
    """who is seen over another one stands beyond him: a bus is longer than we take it for, and seems to be nearer when its foot is hidden"""
    if len(out) < 2:
      return
    left, top, right, bottom = boxes.T
    whole = [min(look.values(), key=lambda place: place[2]) for look in out]
    for i in np.argsort(-bottom):
      wide = np.minimum(right[i], right) - np.maximum(left[i], left)
      before = (bottom > bottom[i] + 2) & (top < bottom[i] - 2) & (wide > .35 * np.minimum(right - left, right[i] - left[i]))
      least = max((whole[j][0] + 5.5 for j in np.flatnonzero(before) if j != i and whole[j][0] < 40), default=0.)
      for name, (x, y, cost, sure, side) in out[i].items():
        if 0. < x < least:
          out[i][name] = least, y * least / max(x, 1.), cost, max(sure, .3), side
      whole[i] = min(out[i].values(), key=lambda place: place[2])

  def _learn(self, one, t, x, y, sure):
    dt = t - one.t
    push = (4., 2.) if one.kind == 'ped' else (12., 4.)
    rough = .3 + max(.03, min(.2, .45 * sure)) * abs(x)
    one.t, one.seen, one.hits = t, t, one.hits + 1
    there = [self._sight(guess.x + guess.vx * dt - self.pose[0], guess.y + guess.vy * dt - self.pose[1])[0] for guess in one.guesses]
    leaps = one.hits > 1 and one.beside < .5 and min(abs(x - ex) for ex in there) > LEAP * rough
    for guess in one.guesses:
      guess.along.wait(dt, push[0] if guess.way or len(one.guesses) == 1 else 1.)
      guess.across.wait(dt, push[1])
      guess.x, guess.y = guess.x + guess.vx * dt, guess.y + guess.vy * dt
      ex, ey = self._sight(guess.x - self.pose[0], guess.y - self.pose[1])
      dx, dy = x - ex, y - ey
      guess.chance *= math.exp(-.35 * min(30., dx * dx / (guess.along.a + rough ** 2))) / math.sqrt(guess.along.a + rough ** 2)
      k, m = guess.along.take(rough)
      # who is not quite as far off as he seems is not quite as far to the side either; seen from the side his way across is what counts
      p, q = guess.across.take(math.hypot(.2 + .008 * abs(x), rough * y / max(x, 3.) * (one.beside < .5)))
      if leaps:                # he never was where he seemed to be, as when he was half hidden: he did not go across there
        p, q, guess.across.a, guess.across.b = 1., 0., (.2 + .008 * abs(x)) ** 2, 0.
      (gx, gy), (gu, gv) = self._ground(k * dx, p * dy), self._ground(m * dx, q * dy)
      guess.x, guess.y, guess.vx, guess.vy = guess.x + gx, guess.y + gy, guess.vx + gu, guess.vy + gv
    whole = sum(guess.chance for guess in one.guesses)
    for guess in one.guesses:
      guess.chance = max(1e-3, guess.chance / whole) if whole > 0 else 1 / len(one.guesses)
    best = one.best
    ahead = self._sight(best.vx, best.vy)[0]
    if len(one.guesses) > 1:
      whole = sum(guess.chance for guess in one.guesses)
      if best.chance > DECIDED * whole or one.hits > 12:
        drives = best.way and best.chance > SURE * whole or abs(ahead) > MOVES[0] + MOVES[1] * x
        if drives:
          self._drives(one, x, ahead, 1.)
        one.guesses, best.way, best.chance = [best], 0, 1.
    elif one.kind in VEHICLES and abs(ahead) > MOVES[0] + MOVES[1] * x:
      self._drives(one, x, ahead, min(1., dt / TURNS_S))

  @staticmethod
  def _drives(one, x, ahead, much):
    """He drives. The farther off he is the less that says, against what is known of the road there. much: how much of it goes in"""
    least = _least(x)
    seen = max(least, min(1 - least, .5 - .5 * math.erf(ahead / math.sqrt(2 * one.best.along.c + 2))))
    odds = seen / (1 - seen) * one.there / (1 - one.there)
    one.toward += much * (odds / (1 + odds) - one.toward)
    one.moved = one.moved or abs(one.toward - .5) > SURE - .5


def _beside(way, x):
  """how far to the left the road has gone by there"""
  if way is None or way.shape[1] < 2:
    return 0.
  return float(np.interp(x, *way[:, :1 + int(np.argmax(np.maximum.accumulate(way[0])))]))
