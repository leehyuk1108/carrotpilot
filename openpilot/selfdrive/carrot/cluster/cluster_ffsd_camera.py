"""Where the FFSD cluster's camera stands (ClusterHudDisplayMode 5): behind our car on the way, over it at a stop, further away
the faster we drive and the wider the road is, back a little for a car that comes before us, and right above our car in R. Plain
calculation: no raylib, nothing of the panel.

The web's FFSD mode follows the same rules with the same numbers (web/src/features/drive/contents/traverse_live/ffsd_camera.js),
but that the camera looks at our rear bumper instead of a little ahead of us at speed: under it are the lanes and the arrival.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

STOP_KPH, STOP_AFTER_S = 1.0, 1.5
GO_KPH, GO_AFTER_S, GO_AT_ONCE_KPH = 3.0, 0.4, 8.0
STAY_S = 3.0                        # after a change none for this long, unless we are clearly off already
SPEED_STALE_S = 1.0                 # the last speed holds this long; then all stays as it is until there is one again
STOP_WITHIN_S, GO_WITHIN_S = 2.0, 1.8
SETTLED = 4.744                     # a critically damped spring is 95 % there after 4.744 / its rate
SLOW_S = 2.5                        # what speed and width ask for on the way
WIDTH_AFTER_S, WIDTH_SAME_M = 2.0, 1.0
FURTHER_MAX = -math.log(0.62)       # as much further away, at most, for a junction ahead of us at a stop
MAX_DT_S, RESET_S = 0.25, 1.0

ROAD_WIDTH_M = 10.5                 # three lanes: with 55 km/h the design's own view
SPEED_ZOOM = ((0.0, 0.82), (30.0, 0.90), (55.0, 1.0), (80.0, 1.14), (110.0, 1.35))
WIDTH_ZOOM = ((3.5, 0.90), (7.0, 0.95), (10.5, 1.0), (14.0, 1.07), (17.5, 1.14))
ZOOM_MIN, ZOOM_MAX = 0.8, 1.27        # our car is no less than 90 px wide
SPEED_PITCH_DEG = ((30.0, 3.0), (55.0, 0.0), (110.0, -4.0))
YAW_DEG = 4.0                       # to where the road or the turn signal goes; our rear bumper stays where it is
SIGNAL_HOLD_S = 1.2                 # a turn signal still counts for this long: some cars tell of each flash of it
# into a bend that we drive it turns further, and so stands on the outside of it: as Reality View does
BEND_LOOK_S, BEND_LOOK_M = 1.6, (6.0, 14.0)      # along our way, so far ahead
BEND_GAIN, BEND_FREE_DEG, BEND_MOST_DEG = 1.7, 4.0, 40.0
BEND_CHANGE_DEG = 12.0, 20.0                       # into the next lane: a way less to the side than that is no bend, more than that is one
BEND_WAY_M = 4.0                                 # a way that is told no further than this says nothing
BEND_MPS = 2.24, 4.47                            # slower than the first it keeps what it has, from the second on it follows
BEND_STILL_MPS, BEND_STILL_S = 0.3, 0.8          # we stand: straight again
BEND_S = 0.7

BACK_WITHIN_S, FORTH_WITHIN_S = 1.3, 1.5          # to right above our car when it goes into R, and out of it
# for a car that is new before us, or comes over from the next lane, and is not seen whole: this much further away, and at a stop as much
# less from above, at most. It goes there once and stays: nobody wants a camera that never rests.
ROOM_LN, ROOM_PITCH = 0.35, math.radians(15.0)
ROOM_AFTER_S, ROOM_WITHIN_S = 0.35, 1.8           # he is not seen whole for this long; then it is there in so long
ROOM_MORE, ROOM_SPARE = 0.04, 0.10                # of all that: so much too little is let go, and so much is added to what he needs
ROOM_LESS, ROOM_STAY_S, ROOM_HOME_S = 0.25, 5.0, 3.0      # back only for so much, that has been too much for so long, and slowly
ROOM_STEPS = 6


@dataclass(frozen=True, slots=True)
class Pose:
  """Of a camera that looks at our rear bumper: how far away it is (the logarithm of its share of the design's distance), and
  how far down and to the right it looks."""
  ln: float
  pitch: float            # radians, as yaw
  yaw: float
  off: float | None = None      # how far below the middle of its lens our bumper is; None: as cluster_road.lens says


def mix(a: Pose, b: Pose, t: float) -> Pose:
  """Neither with an off of its own."""
  return Pose(a.ln + (b.ln - a.ln) * t, a.pitch + (b.pitch - a.pitch) * t, a.yaw + (b.yaw - a.yaw) * t)


def between(table, x: float) -> float:
  """Along ((x, y), ...), straight between the points."""
  if x <= table[0][0]:
    return table[0][1]
  for (x0, y0), (x1, y1) in zip(table, table[1:], strict=False):
    if x <= x1:
      return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
  return table[-1][1]


def drive_zoom(kph: float, width_m: float) -> float:
  return max(ZOOM_MIN, min(ZOOM_MAX, between(SPEED_ZOOM, kph) * between(WIDTH_ZOOM, width_m)))


class Spring:
  """A critically damped spring from 0 to 1: never past its target, and at the same place whatever the time between two frames."""

  def __init__(self, value: float = 0.0) -> None:
    self.value, self.speed = value, 0.0

  def to(self, target: float, rate: float, dt: float) -> float:
    away, push = self.value - target, self.speed + rate * (self.value - target)
    fade = math.exp(-rate * dt)
    self.value, self.speed = target + (away + push * dt) * fade, (self.speed - rate * push * dt) * fade
    if abs(self.value - target) < 1e-4 and abs(self.speed) < 1e-4:
      self.value, self.speed = target, 0.0
    return self.value


def bend_turn(at, reach: float, mps: float, changing: bool = False) -> float:
  """Radians to the right that the camera turns for the way ahead. at(s): the way (ahead, right) s metres along it; reach: as far as it is told;
  changing: into the next lane, which takes the way to the side where the road does not bend."""
  if reach < BEND_WAY_M:
    return 0.0
  x, y = (float(v) for v in at(min(reach, max(BEND_LOOK_M[0], min(BEND_LOOK_M[1], BEND_LOOK_S * mps)))))
  most, free = math.radians(BEND_MOST_DEG), math.radians(BEND_FREE_DEG)
  way = math.atan2(y, max(x, 0.3))
  turn = max(-most, min(most, BEND_GAIN * way))
  share = between(((math.radians(BEND_CHANGE_DEG[0]), 0.0), (math.radians(BEND_CHANGE_DEG[1]), 1.0)), abs(way)) if changing else 1.0
  return math.copysign(max(abs(turn) - free, 0.0), turn) * share


class BendTurn:
  """What of bend_turn is seen, radians."""

  def __init__(self) -> None:
    self.value = self.still = 0.0

  def step(self, to: float, mps: float, dt: float) -> float:
    self.still = self.still + dt if mps < BEND_STILL_MPS else 0.0
    follow = max(0.0, min(1.0, (mps - BEND_MPS[0]) / (BEND_MPS[1] - BEND_MPS[0])))          # slower than that it stays as far round as it is
    to, follow = (0.0, 1.0) if self.still >= BEND_STILL_S else (to, follow)
    self.value += (to - self.value) * (1.0 - math.exp(-dt * follow / BEND_S))
    return self.value


class Room:
  """How much of ROOM_LN and ROOM_PITCH there is, 0..1."""

  def __init__(self) -> None:
    self.at, self.rate = Spring(), SETTLED / ROOM_WITHIN_S
    self.to = self.short = self.idle = 0.0

  def step(self, want: float, dt: float, moves: bool = False) -> None:
    """want: what they need; moves: the camera is just setting out anyway, and takes this along."""
    self.short = self.short + dt if want > self.to + ROOM_MORE else 0.0
    self.idle = self.idle + dt if want < self.to - ROOM_LESS or want <= 0.0 < self.to else 0.0
    if moves or self.short >= ROOM_AFTER_S or self.idle >= ROOM_STAY_S:
      to = min(1.0, want + ROOM_SPARE) if want > 0.0 else 0.0
      self.rate = SETTLED / (ROOM_WITHIN_S if to > self.to or moves else ROOM_HOME_S)
      self.to, self.short, self.idle = to, 0.0, 0.0
    self.at.to(self.to, self.rate, dt)


class AutoView:
  """stopped: seen from above. Call update once a frame, then pose."""

  def __init__(self) -> None:
    self.last: float | None = None
    self._start()

  def _start(self) -> None:
    self.stopped: bool | None = None
    self.top = Spring()
    self.rate = SETTLED / GO_WITHIN_S
    self.since, self.slow_for, self.go_for = STAY_S, 0.0, 0.0
    self.kph: float | None = None
    self.heard = -math.inf
    self.width, self.new_width, self.new_for = ROAD_WIDTH_M, None, 0.0
    self.wide_known = False
    self.slow: list[float] | None = None      # ln, ln of the width alone, pitch, yaw
    self.signal, self.signal_at = 0, -math.inf
    self.further: float | None = None
    self.bend = BendTurn()
    self.room = Room()
    self.back: Spring | None = None           # how far it is to right above our car

  def update(self, now: float, kph: float | None, width_m: float | None = None, bend: float = 0.0, see_ln: float = -math.inf, turn: float = 0.0,
             back: bool = False, room=None, signal: int = 0) -> None:
    """kph: None while the car does not tell it; width_m: of our side of the road or of all that is known, None: not known;
    bend: -1 our way goes left .. 1 right; signal: -1 or 1, the turn signal, which comes before that; see_ln: Pose.ln from above that a
    junction ahead asks for; turn: bend_turn; back: the car is in R; room(): how much of the Room those need who come before us, asked when
    all else is known."""
    dt = 0.0 if self.last is None else now - self.last
    self.last = now
    if not 0.0 <= dt <= RESET_S:                # it was not on the screen: afresh
      self._start()
      dt = 0.0
    dt = min(dt, MAX_DT_S)
    if kph is not None and math.isfinite(kph):
      self.kph, self.heard = abs(kph), now
    known = self.kph if now - self.heard <= SPEED_STALE_S else None
    stopped = self.stopped
    if known is not None:
      self._choose(known, dt)
    self._widen(width_m, dt)
    if signal:
      self.signal, self.signal_at = signal, now
    elif now - self.signal_at > SIGNAL_HOLD_S:
      self.signal = 0
    if known is not None:
      to = self._aims(known, self.signal or bend)
      if self.slow is None:
        self.slow = to
      k = 1.0 - math.exp(-dt / SLOW_S)
      self.slow = [v + (t - v) * k for v, t in zip(self.slow, to, strict=True)]
    want = max(0.0, min(FURTHER_MAX, see_ln - self.wide))
    self.further = want if self.further is None else self.further + (want - self.further) * (1.0 - math.exp(-dt / SLOW_S))
    if known is not None:
      self.bend.step(turn if math.isfinite(turn) else 0.0, known / 3.6, dt)
    self.top.to(1.0 if self.stopped else 0.0, self.rate, dt)
    if self.back is None:
      self.back, self.backing = Spring(float(back)), back
    self.room.step(room() if room is not None and not back else 0.0, dt, stopped is not None and self.stopped != stopped or back != self.backing)
    self.backing = back
    self.back.to(float(back), SETTLED / (BACK_WITHIN_S if back else FORTH_WITHIN_S), dt)

  @property
  def wide(self) -> float:
    """What the road's width alone makes of the distance."""
    return self.slow[1] if self.slow is not None else 0.0

  def _aims(self, kph: float, bend: float) -> list[float]:
    turn = max(-1.0, min(1.0, bend))
    return [math.log(drive_zoom(kph, self.width)), math.log(between(WIDTH_ZOOM, self.width)), math.radians(between(SPEED_PITCH_DEG, kph)),
            math.radians(turn * YAW_DEG)]

  def _choose(self, kph: float, dt: float) -> None:
    if self.stopped is None:                    # the first speed decides, without a move
      self.stopped = kph < STOP_KPH
      self.top = Spring(1.0 if self.stopped else 0.0)
      return
    self.since += dt
    self.slow_for = self.slow_for + dt if kph < STOP_KPH else 0.0
    self.go_for = self.go_for + dt if kph > GO_KPH else 0.0
    if self.stopped:
      change = self.go_for >= GO_AFTER_S - 1e-9 and (self.since >= STAY_S or kph > GO_AT_ONCE_KPH)
    else:
      change = self.slow_for >= STOP_AFTER_S - 1e-9 and self.since >= STAY_S
    if change:
      self.stopped, self.since = not self.stopped, 0.0
      self.rate = SETTLED / (STOP_WITHIN_S if self.stopped else GO_WITHIN_S)

  def _widen(self, width_m: float | None, dt: float) -> None:
    """Another width counts only once it has held: the number of lanes jumps now and then."""
    if width_m is None or not 2.0 < width_m < 80.0:
      self.new_width, self.new_for = None, 0.0
      return
    if not self.wide_known:                     # the first one there is
      self.width, self.wide_known = width_m, True
      return
    if self.new_width is None or abs(width_m - self.new_width) > WIDTH_SAME_M:
      self.new_width, self.new_for = width_m, 0.0
    else:
      self.new_for += dt
    if abs(width_m - self.width) <= WIDTH_SAME_M or self.new_for >= WIDTH_AFTER_S:
      self.width = width_m

  def pose(self, base: Pose, over: Pose, pitches: tuple[float, float] = (0.0, math.radians(89.0)), room: float | None = None) -> Pose:
    """base: the design's view from behind; over: the one from above; pitches: from behind no less and no more. room: what it will be with
    this much of the Room, there where it is going to; None: as it is now."""
    ln, wide, pitch, yaw = self.slow if self.slow is not None else self._aims(55.0, 0.0)
    drive = Pose(base.ln + ln, max(pitches[0], min(pitches[1], base.pitch + pitch)), base.yaw + yaw + self.bend.value)
    top = self.top.value if room is None else float(bool(self.stopped))
    room = max(0.0, min(1.0, self.room.at.value)) if room is None else room
    drive = replace(drive, ln=drive.ln + ROOM_LN * room)
    return mix(drive, replace(over, ln=over.ln + wide + (self.further or 0.0) + ROOM_LN * room, pitch=over.pitch - ROOM_PITCH * room), max(0.0, min(1.0, top)))


def least(fits) -> float:
  """The least of the Room, 0..1, with which fits(room) >= 0; all of it, when that is not enough."""
  if fits(0.0) >= 0.0:
    return 0.0
  if fits(1.0) < 0.0:
    return 1.0
  lo, hi = 0.0, 1.0
  for _ in range(ROOM_STEPS):
    mid = (lo + hi) * 0.5
    lo, hi = (lo, mid) if fits(mid) >= 0.0 else (mid, hi)
  return hi
