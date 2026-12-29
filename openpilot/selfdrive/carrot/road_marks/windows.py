"""Who drives in the lane right beside us, seen through the front doors' windows in the driver camera's recording. Drawing only.

The driver camera looks back and has both front windows in its picture. Through them one sees the lane beside us from about our door to 5 m
behind it, which neither the road camera nor the radar covers. The network that finds cars in the road camera's picture is of little use here
(a door, a wheel or a lamp fills the whole glass: it found 16 of 100), so this goes by how things move, and needs no GPU:

- The view is laid out on a plane parallel to our side. There a vehicle slides along as one piece, whatever part of it can be seen.
- What stands on the ground streams to the rear at least as fast as the road below it. What does not, although below the horizon, drives.
- By night the camera's infrared light comes back from the glass with our clothes and faces in it. It has a colour of its own, so it can be
  taken off. What is left is what shines or is lit outside.
- What never moves is the frame or dirt on the glass, and where the road or somebody goes by there is glass. Both are learned on the way:
  nothing has to be known about the car, and nothing is told before that. How far down the glass goes shows only by who drives beside us
  at night, when the road there is black: in the first minutes he may be told of who is two lanes over.
- Two lanes over, a vehicle stands on its wheels above the sill and no more than its shadow reaches down to it. Beside us its body does.
"""
from __future__ import annotations

from collections import deque

import numpy as np

FOCAL = {(1928, 1208): 567.0, (1344, 760): 425.25}    # px per rad: the driver camera's lens is as wide as a half circle (r = f * angle)
TILT = {(1928, 1208): 18.7, (1344, 760): 16.0}        # deg it looks below straight back when the road camera looks straight ahead
HEIGHT = 1.33                                         # m above the road
PX = 200                                              # columns of the plane for as far along the car as he is away to the side, twice its rows
ALONG = 0.12, 1.60                                    # what of the plane is looked at: along the car to the rear, and up and down
UP, DOWN = 0.30, 0.30
WIDE, HIGH, HORIZON = int((ALONG[1] - ALONG[0]) * PX), int((UP + DOWN) * PX / 2), int(UP * PX / 2)
FINE = 3                                              # the camera's picture is finer: as many places by as many are averaged for a pixel

CELL_W, CELL_H, STEP_X, STEP_Y = 36, 5, 18, 3         # the plane is compared with the one before in pieces
SEEK = 1                                              # rows a piece may have gone up or down
REACH = 48                                            # columns it may have gone
TOP = HORIZON + 3                                     # the first row looked at: farther up things are too far away to tell anything
ROWS, COLUMNS = np.arange(TOP, HIGH - CELL_H + 1, STEP_Y), np.arange(0, WIDE - CELL_W + 1, STEP_X)
GONE = np.arange(-REACH, REACH + 1)
GLASS, PART = 12, 0.1                                 # looks in which something was seen to move there, the road or somebody beside us, and as part
#                                                       of those in which there was anything to be seen
MOST = 4000                                           # looks after which the old ones count half: the camera may be turned, or be put into another car
TURNS = 2                                             # pictures for one look through a window: the two take turns, which costs half and finds as much
LEARN_EVERY = 4                                       # looks, for pieces that are no glass, or not known to be
STILL_S, STILL = 15.0, 0.45                           # of the last seconds something was there that never moves
BACKGROUND_S = 5.0

ALIKE, CLEAR = 0.65, 0.07                             # how well a piece must be found again, and how much better than elsewhere
CONTRAST, SOME_CONTRAST = 4.0, 1.5
EVEN = 0.5                                            # contrast up to which there is nothing a piece could be found by
SLOWER, STREAMS = 0.7, 0.8                            # of the speed at which the ground streams by there: he drives; it stands
# How fast the ground does, of what the camera's height and a level car make of it: at first, at least and at most. A camera that is not quite
# level or higher up than it is said to be has the ground slower on one side, up to a quarter. So that is learned: a quarter of all that
# streams by is slower, since who stands on the ground does so nearer to us than the ground that is seen beside his head
GROUND, GROUND_PART, GROUND_STEP = (0.8, 0.55, 1.1), 0.25, 0.001
STANDING, SLOW, WALK = 1.5, 2.5, 5.0                  # m/s. While we stand nothing is told: who walks by looks the same
LOOKS = 2                                             # the pieces of these are averaged
BEGIN, STAY = 2.5, 1.5                                # pieces to begin with and to go on
COMES = 1.5                                           # columns a frame: to begin with he has to come along the glass, then he may stay beside us
HOLD_S = 0.6
SAME, AGAIN = 3, 3                                    # columns a frame he may have become faster or slower since he was last found, and how
#                                                       many looks ago that may be: what a pattern looks like by chance does not come again
RESTS_S, RESTS = 0.8, 0.5                             # what looks this much the same after so long lies on the glass or is mirrored in it: nobody
#                                                       keeps beside us to the centimetre
SILL_TAU, SILL_ON, SILL_OFF = 0.28, 0.6, 0.35         # how often he has reached down to the sill lately

INFRARED = 2.6, 2.05                                  # the driver camera's own light: red and blue for one of green
NIGHT, STILL_NIGHT, NIGHT_LIGHT = 1.9, 1.7, 60.0


def places(side: int, size: tuple[int, int], down: float = 0.0, fine: int = 1) -> tuple[np.ndarray, np.ndarray]:
  """Where in the driver camera's picture the plane's pixels are, fine x fine for each: HIGH * fine x WIDE * fine. side: 1 left, -1 right;
  down: deg the road camera looks down"""
  column, row = np.meshgrid((np.arange(WIDE * fine) + 0.5) / fine - 0.5, (np.arange(HIGH * fine) + 0.5) / fine - 0.5)
  back, up = ALONG[0] + column / PX, (HORIZON - row) / PX * 2
  tilt, focal = np.radians(TILT[size] - down), FOCAL[size]
  below, ahead = -up * np.cos(tilt) - back * np.sin(tilt), back * np.cos(tilt) - up * np.sin(tilt)
  off = np.hypot(1.0, below)
  reach = focal * np.arctan2(off, ahead) / off
  return size[0] / 2 + side * reach, size[1] / 2 + below * reach


def outside(blue: np.ndarray, green: np.ndarray, red: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """The light from outside, and what of the green is our own infrared light"""
  own = np.maximum(0.0, ((red + blue) / 2 - green) / (sum(INFRARED) / 2 - 1))
  return np.clip(green - own, 0, 255), own


def level(plane: np.ndarray, half: int, axis: int = 1) -> np.ndarray:
  """The mean of so many pixels to both sides of each"""
  pad = [(half + 1, half) if i == axis else (0, 0) for i in range(2)]
  run = np.cumsum(np.pad(plane, pad, mode='edge'), axis, dtype=np.float32)
  n, size = plane.shape[axis], 2 * half + 1
  return (run[:, size:size + n] - run[:, :n] if axis else run[size:size + n] - run[:n]) / size


def sums(plane: np.ndarray, rows: int) -> np.ndarray:
  """The sum over rows x CELL_W from each pixel on, to the right and down"""
  run = np.zeros((plane.shape[0] + 1, plane.shape[1] + 1))
  run[1:, 1:] = plane.cumsum(0, dtype=float).cumsum(1)
  return run[rows:, CELL_W:] - run[:-rows, CELL_W:] - run[rows:, :-CELL_W] + run[:-rows, :-CELL_W]


def compare(before: np.ndarray, now: np.ndarray, box: tuple[int, int, int, int]) -> tuple[np.ndarray, np.ndarray]:
  """How much each piece's middle rows of before look like now after they have gone so many columns, -1..1: ROWS x COLUMNS x GONE; and their
  contrast. box: only those from the first to the last of ROWS and of COLUMNS"""
  high, count = CELL_H - 2 * SEEK, (CELL_H - 2 * SEEK) * CELL_W
  rows, columns = ROWS[box[0]:box[1] + 1], COLUMNS[box[2]:box[3] + 1]
  top, at, first, blocks = rows[0] + SEEK, rows - rows[0], columns[0], len(columns) + 1
  tall, across = rows[-1] - rows[0] + high, blocks * STEP_X
  old = before[top:top + tall]
  a, aa = (sums(p, high)[at][:, columns] for p in (old, old * old))
  spread = np.maximum(aa - a * a / count, 0.0)
  best, least = np.full((len(rows), len(columns), len(GONE)), -1.0), count * EVEN ** 2
  to = columns[:, None] + GONE
  there = (to >= 0) & (to <= WIDE - CELL_W)
  to = np.clip(to, 0, WIDE - CELL_W)
  wide = np.pad(now, ((0, 0), (REACH, REACH)))[:, first:first + across + 2 * REACH]
  for up in range(-SEEK, SEEK + 1):
    part = slice(top + up, top + up + tall)
    b, bb = (sums(p, high)[at][:, to] for p in (now[part], now[part] ** 2))
    moved = np.lib.stride_tricks.sliding_window_view(wide[part], across, 1)
    each = (old[:, None, first:first + across] * moved).reshape(tall, len(GONE), blocks, STEP_X).sum(3)
    both = each[..., :-1] + each[..., 1:]                    # two blocks are as wide as a piece
    both = sum(both[at + i] for i in range(high)).transpose(0, 2, 1)
    alike = (both - a[..., None] * b / count) / np.sqrt(np.maximum(spread, least)[..., None] * np.maximum(bb - b * b / count, least))
    best = np.maximum(best, np.where(there, alike, -1.0))
  return best, np.sqrt(spread / count)


class Window:
  """One side's. step() with every picture, then `beside` says whether somebody drives in the lane right beside us"""
  def __init__(self, height: float = HEIGHT, learned=None, turn: int = 0, side: int = 1):
    """learned: what another drive has; turn: at which of TURNS pictures it looks; side: 1 left, -1 right"""
    self.height, self.side = height, side
    shape = len(ROWS), len(COLUMNS)
    self.moved, self.looked, self.still, ground = (np.zeros(shape), np.zeros(shape), np.full(shape, 0.25), np.full(shape, GROUND[0])) \
      if learned is None else np.array(learned, float)
    self.ground = np.clip(ground.mean(1), *GROUND[1:])          # for each of ROWS
    if self.moved.shape != shape:
      raise ValueError('Glass')
    self.glass = self._glass()
    self.background, self.past, self.count, self.since = np.zeros((HIGH, WIDE), np.float32), [], turn, 0.0
    self.seen, self.went = deque(), (None, 0)                   # the pictures of the last RESTS_S; how fast he went, and looks since
    self.coming, self.along = [0] * LOOKS, [0] * LOOKS
    self.hold = self.sill = 0.0
    self.pieces, self.somebody, self.beside = [], False, False

  def _glass(self) -> np.ndarray:
    return (self.moved >= GLASS) & (self.moved >= PART * self.looked) & (self.still < STILL)

  @property
  def learned(self) -> np.ndarray:
    """For each piece in how many looks something moved there, in how many there was anything, how much of the time that never moves, and
    how fast the ground streams by"""
    return np.stack([self.moved, self.looked, self.still, np.broadcast_to(self.ground[:, None], self.moved.shape)])

  def forget(self, gone: float = np.inf):
    """The next picture does not follow the one before, but comes so many s after it: whoever was beside us then may have left"""
    self.past, self.pieces, self.coming, self.along = [], [], [0] * LOOKS, [0] * LOOKS
    self.seen.clear()
    self.went = None, 0
    self.hold -= gone
    if self.hold <= 0:
      self.hold = self.sill = 0.0
      self.somebody = self.beside = False

  def step(self, light: np.ndarray, own: np.ndarray, speed: float, dt: float = 0.05, turn: float = 0.0) -> bool:
    """light, own: from outside(), HIGH x WIDE; speed: ours in m/s; turn: how fast we turn to the left, rad/s"""
    lit = max(4.0, float(np.median(light)))
    inside = np.zeros((HIGH, WIDE), bool)
    if float(own.mean()) > 6.0:          # hands and faces before the glass are much brighter in it than what the glass sends back
      inside = own > max(45.0, 2.2 * float(np.median(own)))
      if inside.any():
        inside = level(level(inside.astype(np.float32), 6), 2, 0) > 1e-3
    even = np.pad(light, 1, mode='edge')
    even = 0.5 * even[:, 1:-1] + 0.25 * (even[:, :-2] + even[:, 2:])
    detail = 0.5 * even[1:-1] + 0.25 * (even[:-2] + even[2:])
    detail = detail - level(detail, 20)  # lines that go along the car look the same wherever they have gone
    now = np.where(inside, 0.0, detail - self.background * lit).astype(np.float32)
    self.background += (detail / lit - self.background) * min(1.0, dt / BACKGROUND_S)
    self.past = [*self.past[-4:], now]
    self.seen.append((detail.astype(np.float32), dt))
    while sum(d for _, d in self.seen) - self.seen[0][1] > RESTS_S:
      self.seen.popleft()
    self.count += 1
    self.since += dt
    if self.count % TURNS:
      return self.beside
    back = 1 if speed > WALK else 2 if speed > SLOW else 4
    self.glass = self._glass()
    known = len(self.past) > back and speed >= STANDING
    self.pieces = self._match(self.past[-1 - back], now, inside, speed * dt * back, speed, turn * dt * back, back) if known else []
    self._decide(self.since)
    self.since = 0.0
    return self.beside

  def _rests(self, rows, columns):
    """Which pieces look as they did RESTS_S ago"""
    old, new = self.seen[0][0], self.seen[-1][0]
    if sum(d for _, d in self.seen) < 0.8 * RESTS_S:
      return np.ones((len(rows), len(columns)), bool)           # not known yet
    at, count = np.ix_(rows, columns), CELL_H * CELL_W
    a, b, aa, bb, ab = (sums(p, CELL_H)[at] for p in (old, new, old * old, new * new, old * new))
    return ab - a * b / count >= RESTS * np.sqrt(np.maximum(aa - a * a / count, count * EVEN ** 2) * np.maximum(bb - b * b / count, count * EVEN ** 2))

  def _match(self, before, now, inside, went, speed, turned, back):
    """[(row, column, columns to the rear)] of the pieces that are his"""
    whole, glass = self.count // TURNS % LEARN_EVERY == 0, self.glass
    if whole:
      box = 0, len(ROWS) - 1, 0, len(COLUMNS) - 1
    elif glass.any():
      box = *np.flatnonzero(glass.any(1))[[0, -1]], *np.flatnonzero(glass.any(0))[[0, -1]]
    else:
      return []
    part = slice(box[0], box[1] + 1), slice(box[2], box[3] + 1)
    rows, columns, glass = ROWS[part[0]], COLUMNS[part[1]], glass[part]
    alike, contrast = compare(before, now, box)
    clear = sums(inside, CELL_H)[np.ix_(rows, columns)] <= CELL_W / 4
    shift, sure = GONE[alike.argmax(2)], alike.max(2)
    # as we turn everything goes round us, on the plane the more the farther along: only what is left of the way tells how it moves itself
    round_us = np.rint(-self.side * turned * PX * (1 + (ALONG[0] + (columns + CELL_W / 2) / PX) ** 2)).astype(int)
    slid = shift - round_us
    level = (went / self.height * (rows + CELL_H / 2 - HORIZON) * 2)[:, None]      # columns the ground there would have gone to the rear
    road = level * self.ground[part[0], None]                                      # and has gone

    def most(where):
      return np.where(where, alike, -1.0).max(2)
    seen = clear & (contrast >= SOME_CONTRAST)
    fast = speed > SLOW
    streams = slid >= STREAMS * road
    times = np.where(glass, 1, LEARN_EVERY if whole else 0) * (seen & fast)
    if fast:
      self.still[part] += (((np.abs(shift) <= 1) & (sure > 0.5)) - self.still[part]) * np.minimum(1.0, times * self.since / STILL_S)
      self.looked[part] += times
      self.moved[part] += times * ((road > 5) & streams & (sure > 0.6))
      if self.looked.max() > MOST:
        self.moved /= 2
        self.looked /= 2
    found = seen & glass & (contrast >= CONTRAST) & (sure >= ALIKE) & (sure - most(np.abs(GONE - shift[..., None]) > 6) >= CLEAR)
    if fast:                                                    # what is slower than the ground can be drives, or is on the glass
      told = found & (level > 5) & (np.abs(shift) > 1) & (np.abs(shift) < REACH) & (slid > (GROUND[1] - 0.15) * level)
      slow = (slid < road) & told
      self.ground[part[0]] = np.clip(self.ground[part[0]] + GROUND_STEP * (GROUND_PART * told.sum(1) - slow.sum(1)), *GROUND[1:])
    drives = found & (road >= 3) & (slid < SLOWER * road) & (sure - most(GONE - round_us[:, None] >= 0.85 * road[..., None]) >= CLEAR)
    if drives.any():
      drives &= ~(rests := self._rests(rows, columns))
    # he slides along as one piece: those that drive for certain say how fast, and what goes with them is his too
    certain, (last, ago) = slid[drives], self.went
    self.went = (last, ago + 1) if ago < AGAIN else (None, 0)
    if len(certain) < 2:
      return []
    together = (np.abs(certain[:, None] - certain) <= 2).sum(1)
    if together.max() < 2:
      return []
    his_shift = certain[together.argmax()]
    his = found & ~rests & (np.abs(slid - his_shift) <= 1 + drives)
    # he hides the road and what stands beside it: where that is seen to stream by, he is not
    across = np.flatnonzero(his.any(0))
    if (found & streams & (road >= 3))[:, across[0]:across[-1] + 1].sum() >= his.sum():
      return []
    self.went = his_shift / back, 1
    if last is None or abs(self.went[0] - last) > SAME:
      return []
    if abs(his_shift) > 1:                                      # there is glass wherever he is seen to go by, down to the end of it
      self.moved[part] += times * ((np.abs(slid - his_shift) <= 1) & (np.abs(shift) > 1) & (contrast >= CONTRAST) & (sure >= ALIKE))
    return [(int(rows[i]), int(columns[j]), int(shift[i, j])) for i, j in np.argwhere(his)]

  def _reaches(self) -> bool:
    """Whether he is seen down to the end of the glass. A column may not know yet how far that goes, so its neighbours are asked too"""
    lowest = np.pad(np.where(self.glass, ROWS[:, None], -1).max(0), 2, mode='edge')
    lowest = np.lib.stride_tricks.sliding_window_view(lowest, 5).max(1)
    # farther down than the last row there may be glass as well. Then only that row shows no wheels of who is two lanes over
    return any(row >= min(lowest[column // STEP_X] - STEP_Y, ROWS[-1]) + STEP_Y * (lowest[column // STEP_X] == ROWS[-1]) for row, column, _ in self.pieces)

  def _decide(self, dt):
    count = len(self.pieces)
    comes = count > 0 and abs(float(np.median([shift for *_, shift in self.pieces]))) >= COMES
    self.coming, self.along = [*self.coming[1:], count if comes else 0], [*self.along[1:], count]
    self.hold -= dt
    if sum(self.coming) >= BEGIN * LOOKS or self.hold > 0 and sum(self.along) >= STAY * LOOKS:
      self.hold = HOLD_S
    self.somebody = self.hold > 0
    if not self.somebody:
      self.sill, self.beside = 0.0, False
      return
    if count > 1:
      self.sill += (self._reaches() - self.sill) * SILL_TAU
    self.beside = self.sill >= (SILL_OFF if self.beside else SILL_ON)


class Windows:
  """Both, out of the driver camera's pictures. The driver sits on the left, and the camera sees him on the right"""
  def __init__(self, size: tuple[int, int], strides: tuple[int, int], down: float = 0.0, height: float = HEIGHT, learned=(None, None)):
    """strides: bytes from one row to the next, of the brightness and of either colour"""
    (width, tall), self.taps = size, []
    for side in (1, -1):
      taps = []
      for half, stride, fine in ((1, strides[0], FINE), (2, strides[1], 2)):
        x, y = (np.floor(p / half).astype(np.int64) for p in places(side, size, down, fine))
        flat = np.clip(y, 0, tall // half - 1) * stride + np.clip(x, 0, width // half - 1)
        taps.append(flat.reshape(HIGH, fine, WIDE, fine).transpose(1, 3, 0, 2).reshape(-1, HIGH, WIDE).astype(np.intp))
      self.taps.append(taps)
    self.sides = [Window(height, one, turn, side) for turn, (one, side) in enumerate(zip(learned, (1, -1), strict=True))]
    self.night = False

  def forget(self, gone: float = np.inf):
    for window in self.sides:
      window.forget(gone)

  def step(self, y: np.ndarray, u: np.ndarray, v: np.ndarray, speed: float, dt: float = 0.05, turn: float = 0.0) -> tuple[bool, bool]:
    """y, u, v: YUV 4:2:0 as bytes in a row; turn: how fast we turn to the left, rad/s. Returns whether there is somebody (on the left, on the right)"""
    seen = []
    for bright, colour in self.taps:
      luma, cb, cr = (plane.take(taps).sum(0, dtype=np.uint16).astype(np.float32) / len(taps) for plane, taps in ((y, bright), (u, colour), (v, colour)))
      luma, cb, cr = luma * 1.164 - 18.6, cb - 128, cr - 128
      seen.append((luma + 2.017 * cb, luma - 0.392 * cb - 0.813 * cr, luma + 1.596 * cr))
    # by night our infrared light is all there is in the cabin (the plane's lower part), and far redder than anything outside
    cabin = np.concatenate([np.stack([part[HORIZON + 25:].ravel() for part in one]) for one in seen], 1)
    red = float(np.median(cabin[2] / np.maximum(cabin[1], 1.0)))
    self.night = red > (STILL_NIGHT if self.night else NIGHT) and min(float(np.median(one[1][:HORIZON + 20])) for one in seen) < NIGHT_LIGHT
    for window, (blue, green, red_) in zip(self.sides, seen, strict=True):
      light, own = outside(blue, green, red_) if self.night else (np.clip(green, 0, 255), np.zeros_like(green))
      window.step(light, own, speed, dt, turn)
    return self.sides[0].beside, self.sides[1].beside
