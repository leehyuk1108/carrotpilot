"""HUD layout 3's sport screen: a full-throttle start and its times, pure logic (no raylib).

It comes up for a floored accelerator only (user, 2026-12-30: with half of the pedal it came too often), or one as far down as
ClusterHudSportGas says.

Standing in D, both pedals down arm it: the screen comes up and waits, and the moment the brake is let go the clock
runs. Flooring the accelerator from a standstill without the brake brings it up as well, timed from that press. Either
way the start is the same moment: the accelerator is down and the brake is not. The clock stops at 100 km/h and keeps
the 0-60 on the way. Lifting off or braking before that ends the run, with 0-60 as its result if it got there. Half a
minute after a run (user) the driving layout is back, and a new hard press in it starts the clock from 0; engaging
openpilot brings it back at once, as do P, R and N, and a critical alert covers this screen with it.

Flooring the accelerator on the move brings it up too (user, 2026-12-30), for the speed, the g and the engine: there is no
goal then, the time runs from that press, or from the end of openpilot's driving with the foot down, until the foot eases off, and stays with the speeds it went from and to. What it
took from 60 to 100 and from 80 to 120 on the way is told by itself.

Each time is held against the car's best over the same span, which the machine that draws keeps in a file (Bests). While
a wheel spins, any of the four, the lamp that cars have for it blinks by the speed.

The screen (user, 2026-12-26, after some twenty drafts): the speed large and slanted in the middle, a round g meter on
the left, the time on the right, the gear by the speed, and along the panel's bottom edge the engine's speed as light that
runs in from both ends. The turn pill stays; the arrival does not. Nothing moves when a digit changes: every figure has
its own place, and only another digit more moves what stands by the speed.

Accuracy. The panel draws 30 frames a second and a Jetson gets the car 20 times a second, so nothing is timed by
frames: every time comes from carState's own stamp on the comma's clock, and a speed is crossed where the line between
the two readings around it crosses. A pedal has no such line; its moment is the middle between the two readings, at
most half their distance off: 25 ms at 20 a second. At ClusterHudFps 5, or when readings go missing just then, it is
more, and the result says how much.

Speed. The goals are the cluster's 60 and 100 (user, 2026-12-26), the number this layout shows: on the Traverse 100 there
is 95 by the wheels, which agree with GPS. The g go by the wheels. Spinning ones do not count for either: in the one
full-throttle start on record (00000312--24, 2026-12-17) the front ones spun, at 45.7 s the mean of all four said
56.7 km/h, the rear axle 48.8, and carState.aEgo peaked at 10.2 m/s2 where the car did about 4.
"""
from __future__ import annotations

import json
import math
import os
import threading
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

try:
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_reverse as RV
  from cluster_models import ClusterUiState, HudLaunchCar, HudLaunchInput
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_reverse as RV
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState, HudLaunchCar, HudLaunchInput

Color = tuple[int, int, int, int]
G = 9.80665
KPH = 1.0 / 3.6
MPH = 1.609344 / 3.6

# --- the car's readings ------------------------------------------------------------------------------------------------
# carState.gas at rest and on the floor. With a comma pedal it is that board's reading: on the Traverse 12.8 and 323.4
# (logs of Dec 2026); on the Bolts' at rest 4, and along the ECM's own 0..254 about 230 on the floor.
GAS_SPAN = {**dict.fromkeys(("gm", "hyundai", "ford", "rivian", "tesla", "toyota", "volkswagen"), (0.0, 1.0)),
            "chrysler": (0.0, 100.0)}
HYUNDAI_HYBRID, HYUNDAI_CANFD = 1 << 10, 1 << 13     # HyundaiFlags
GAS_SPAN_CANFD_HYBRID = (0.0, 0.25)                  # scaled twice: by its DBC, and as the 10 bits it comes in
PEDAL_SPAN = {"CHEVROLET_TRAVERSE": (12.84, 323.4)}
PEDAL_SPAN_GM = (4.0, 230.0)


def hyundai_canfd(car: HudLaunchCar) -> bool:
  return car.brand == "hyundai" and bool(car.flags & HYUNDAI_CANFD)


def gas_percent(value) -> int:
  """GAS_PARAM as it is used. A comma that does not have it yet says nothing or 0."""
  try:
    percent = int(value)
  except (TypeError, ValueError):
    return GAS_PERCENT
  return max(GAS_PERCENT_MIN, min(GAS_PERCENT, percent)) if percent > 0 else GAS_PERCENT


def gas_fraction(gas: float | None, pressed: bool, car: HudLaunchCar) -> float | None:
  """How far the foot is down; None where the car does not tell: its unit is not known here (a Honda's, a Subaru's), or it
  only says that the pedal is down (most Toyotas, Hyundai's CAN FD engines)."""
  span = GAS_SPAN.get(car.brand)
  if car.brand == "gm" and car.pedal_board:
    span = PEDAL_SPAN.get(car.model, PEDAL_SPAN_GM)
  elif hyundai_canfd(car) and car.flags & HYUNDAI_HYBRID:
    span = GAS_SPAN_CANFD_HYBRID
  if gas is None or not math.isfinite(gas) or span is None or (pressed and gas <= 0.0):
    return None
  return max(0.0, min(1.0, (gas - span[0]) / (span[1] - span[0])))


def brake_down(car_state, car: HudLaunchCar) -> bool:
  """With both pedals down a Hyundai or Kia (CAN) reports the accelerator alone (TCS13 DriverOverride 1, in the Elantra's
  logs); its brake lamp still tells the brake. The hold lights it too, and with CAN FD carState lights it whenever the car
  slows down."""
  masked = car.brand == "hyundai" and not hyundai_canfd(car) and car_state.gasPressed
  return bool(car_state.brakePressed) or (masked and bool(car_state.brakeLights) and not car_state.brakeHoldActive)


def gear_of(car_state, car: HudLaunchCar) -> tuple[int, int]:
  """The gear it is in and the one it was told to go to; 0 where the car does not tell."""
  if car.single_speed:
    return 0, 0
  gear = getattr(car_state, "transmissionGear", None)
  if gear is not None and gear.valid and gear.engaged:
    return gear.engaged, gear.commanded
  step = int(getattr(car_state, "gearStep", 0))
  return (step, 0) if 1 <= step <= 10 else (0, 0)


INNER_MPS = 0.9           # an axle's middle is this much faster than the two slowest wheels in a tight turn, 0.7 at most


def ground_speed(wheels: tuple[float, float, float, float], mean: float) -> float:
  """The slower axle's speed (fl, fr, rl, rr), also while it stands and the other one spins; the car's mean only when no
  wheel reports. With a wheel of each axle spinning the two slowest ones tell it."""
  if not any(wheels):
    return mean
  return min(wheels[0] + wheels[1], wheels[2] + wheels[3], sum(sorted(wheels)[:2]) + 2.0 * INNER_MPS) * 0.5


# Pulling away and speeding up, sharp turns and all, no wheel of the three cars ran more than 0.90 m/s ahead in 497 minutes
# of their logs; the front ones of the Traverse floored from a standstill 5.4, a Bolt's in a tight turn 6.8.
SPIN_ON, SPIN_OFF = 1.2, 0.6
TURN_MPS = 1.8            # with both wheels of a side ahead it may be a turn, which made 1.4 at most


def _ahead(wheels: tuple[float, float, float, float]) -> tuple[float, float]:
  """How far a front and a rear wheel run ahead of the other one on their side and of the second slowest."""
  second = sorted(wheels)[1]
  fl, fr, rl, rr = wheels
  return max(min(fl - rl, fl - second), min(fr - rr, fr - second)), max(min(rl - fl, rl - second), min(rr - fr, rr - second))


def wheel_spin(wheels: tuple[float, float, float, float]) -> float:
  """How far (m/s) a wheel (fl, fr, rl, rr) runs ahead of the ones that roll, whichever it is. In a turn the outer two are
  ahead together, so it is held against the other one on its side; and against the second slowest, as one that a brake
  slows says nothing of the rest. With all four spinning there is nothing to tell it by."""
  return max(0.0, *_ahead(wheels), max(wheels) - sorted(wheels)[1] - TURN_MPS)


def speed_sure(wheels: tuple[float, float, float, float]) -> bool:
  """Whether an axle rolls, which then tells the speed: not with a wheel of each spinning."""
  axle = min(wheels[0] + wheels[1], wheels[2] + wheels[3]) * 0.5
  return axle - sum(sorted(wheels)[:2]) * 0.5 <= INNER_MPS and min(_ahead(wheels)) < SPIN_ON


def lateral_g(pose, speed: float) -> float | None:
  """From livePose's turn rate, which is about the axis down through the car: + turning right. In the Traverse's logs it
  follows the steered path (correlation 0.994) with less noise than the accelerometer; its carState.yawRate stays 0."""
  rate = getattr(pose, "angularVelocityDevice", None)
  if rate is None or not rate.valid or not math.isfinite(rate.z):
    return None
  return rate.z * speed / G


SLIP = 1.03               # the driven wheels run this much ahead when the car pulls hard without spinning them


def cluster_speed(cluster: float, filtered: float, ground: float) -> float:
  """What the cluster reads (carState.vEgoCluster, made from vEgo, the mean of the wheels), less what a spin adds."""
  if cluster <= 0.0 or filtered <= 0.0:
    return ground
  return min(cluster, ground * SLIP * cluster / filtered)


def launch_input(car_state, t_s: float, car: HudLaunchCar, pose=None, op_engaged: bool = False) -> HudLaunchInput | None:
  """From a carState and the time it was stamped; pose is the livePose at hand."""
  try:
    wheels = car_state.wheelSpeeds
    wheels = wheels.fl, wheels.fr, wheels.rl, wheels.rr
    speed, spin = ground_speed(wheels, car_state.vEgoRaw), wheel_spin(wheels)
    cluster = cluster_speed(car_state.vEgoCluster, car_state.vEgo, speed)
    if not all(map(math.isfinite, (speed, t_s, cluster, spin))):
      return None
    gas_on = bool(car_state.gasPressed)
    return HudLaunchInput(t_s, max(0.0, speed), bool(car_state.standstill), gas_on, brake_down(car_state, car),
                          gas_fraction(car_state.gas, gas_on, car), lateral_g(pose, speed), *gear_of(car_state, car),
                          op_engaged, max(0.0, cluster), spin, car.model, speed_sure(wheels))
  except (AttributeError, TypeError, ValueError):
    return None


# --- a run -------------------------------------------------------------------------------------------------------------
OFF, READY, RUN, DONE, STOPPED = "off", "ready", "run", "done", "stopped"
READY_HOLD_S = 0.28       # both pedals about 0.3 s: a foot going from one to the other may touch both
READY_KEEP_S = 1.5        # and the screen waits this long for a foot that let go
# The accelerator on the floor. In 510 minutes of the Traverse's, the Bolts' and the Malibu's logs a floored one read 0.97
# to 1.00, and the deepest of the others 0.69. An Avante's everyday driving goes deeper: past 0.5 18 times in 35 minutes and
# to 0.84, floored 0.99 once. The room under 0.97 is for a car whose floor reads a little less.
HARD_GAS = 0.9
ARMED_LESS = 0.2          # and with the brake on it stays armed this much under it, as a foot on the floor may waver
# How far down it has to be is a setting (user, 2026-12-30), in percent. Over 90 a floored pedal might not get there; under
# 40 everyday driving does, and it has to stay clear of ROLL_EASE_GAS.
GAS_PARAM = "ClusterHudSportGas"
GAS_PERCENT, GAS_PERCENT_MIN = 90, 40
# Where the car does not say how far the pedal is down, how hard it pulls away does: over PULL_S the full-throttle start
# did 6.7 m/s2, of the 84 everyday ones on record (Traverse, Malibu, Bolt) one 3.8 and the others 2.7 at most. Had those
# cars and the Avante not told their pedal, 3.0 would have brought the screen up 14 times and 9 of them without a floored
# one, 4.0 7 times and 2. A slow car may not get there: it still has the two pedals together. More than PULL_MAX is no car:
# as card starts, a car on the move reads 0 km/h once and its speed the next moment. From a stop the wheels' own first
# reading may be PULL_STEP.
PULL_S, PULL_MPS2, PULL_MAX, PULL_STEP = 0.5, 4.0, 12.0, 1.0
PULL_PER_GAS = 2.5        # so much less of it for a pedal set lower: 4 at 90 %, 3 at 50 %
PULL_EASE_MPS2 = 1.5      # under this the foot is off it again: a change up pulls less than PULL_MPS2, with the foot down
# A reading further than this from the last good one, over what PULL_MAX gives, jumped: a cluster steps by 1 km/h, and 4 of
# 2.7 million in the three cars' logs did, three of them by 25 km/h and more. It is left out, and the run makes no best.
JUMP_MPS = 0.6
HARD_WITHIN_S = 3.0
ROLL_S, ROLL_MPS = 1.0, 3.0 * KPH   # the car may creep this much between the brake and the accelerator
LIFT_S = 0.7              # off the accelerator this long ends a run
MAX_RUN_S = 40.0
NO_MOVE_S = 5.0           # down, and the car does not go (the parking brake)
RESULT_S = 30.0           # a run that ended stays up this long, whatever came of it (user)
STALE_S = 0.6             # without the car's data
EDGE_S = 0.1              # how long a pedal was held counts at most this much of the gap it changed in
OFF_SHOWN_S = 0.06        # a start less certain than this is shown with the result
# On the move it has to stay there ROLL_HOLD_S, so that no single reading brings the screen up, and the foot is off it again
# under ROLL_EASE_GAS: a driver who has passed goes on with some of the pedal down.
ROLL_HOLD_S = 0.1
ROLL_EASE_GAS = 0.3
# Where the car does not say how far the pedal is down: PULL_MPS2 up to this speed and less over it, as the same power
# pulls less there.
ROLL_PULL_MPS = 45.0 * KPH


@dataclass(frozen=True)
class Pass:
  """Speeds a run on the move is timed between."""
  low: float                # m/s
  high: float
  low_text: str
  high_text: str


@dataclass(frozen=True)
class Goals:
  first: float              # m/s, from a standstill
  final: float
  first_text: str
  final_text: str
  unit: str
  passes: tuple[Pass, ...]


# Half a unit less: from there the number on the screen reads it (cluster_layout3.display_speed rounds).
METRIC = Goals(59.5 * KPH, 99.5 * KPH, "60", "100", "km/h",
               (Pass(59.5 * KPH, 99.5 * KPH, "60", "100"), Pass(79.5 * KPH, 119.5 * KPH, "80", "120")))
IMPERIAL = Goals(29.5 * MPH, 59.5 * MPH, "30", "60", "mph",
                 (Pass(29.5 * MPH, 49.5 * MPH, "30", "50"), Pass(49.5 * MPH, 69.5 * MPH, "50", "70")))


@dataclass(frozen=True)
class Record:
  first_s: float | None = None
  final_s: float | None = None
  off_s: float = 0.0              # how far off the start may be


@dataclass(frozen=True)
class Result:
  low_text: str
  high_text: str
  key: str                        # what its best is kept under
  seconds: float
  sure: bool                      # the start is known to OFF_SHOWN_S and a car can do it: it may be a best


@dataclass(frozen=True)
class Press:
  """The accelerator going far down on the move."""
  t_s: float                      # when
  mps: float                      # how fast the car then was, on the cluster
  off_s: float                    # how far off that may be
  seen_s: float                   # the first reading that said so


def shown_mps(at: HudLaunchInput) -> float:
  return at.speed_mps if at.cluster_mps is None else at.cluster_mps


class LaunchTimer:
  """Follows the pedals and the speed, one carState at a time."""

  def __init__(self) -> None:
    self.phase = OFF
    self.run = 0                    # which one is shown
    self.record = Record()          # of the run now shown
    self.stopped_s = 0.0            # a run without one: how long it went
    self._prev: HudLaunchInput | None = None
    self._seen = -1e9               # when a new reading last came, on this screen's clock
    self._stood = -1e9
    self.need(GAS_PERCENT)
    self._car = ""
    self._tells = False             # this car has said how far its pedal is down. An Avante leaves it out for up to 0.17 s at
                                    # a time, and what is known of its foot stays as it was until it says so again
    self._both: float | None = None
    self._deep = False              # that began with the accelerator on the floor
    self._held = -1e9               # when the two were last known to be down
    self._told = -1e9               # when the depth was last known
    self._ready = -1e9
    self._start: float | None = None      # of a run, shown or not yet
    self._start_here = 0.0                # the same moment on this screen's clock
    self._lifted: float | None = None
    self._hidden = Record()               # of a start that may still turn into a run
    self._speeds: deque[tuple[float, float]] = deque()    # and its speeds over the last PULL_S
    self._until = 0.0
    self._goals = METRIC
    # a run that began on the move
    self.from_mps: float | None = None    # how fast it went then, on the cluster; None: the run shown is from a standstill
    self.to_mps = 0.0                     # and as the foot eased off
    self.passing: dict[Pass, float] = {}  # those it is in now, and how long after the start it came to them
    self.passed: dict[Pass, float] = {}   # and how long each took that it has done, the last one last
    self._eased: tuple[float, float] | None = None        # when that was, and the speed
    self._pressed: Press | None = None    # far down, and perhaps not for ROLL_HOLD_S yet
    self._off = False                     # the foot is off it, or nearly
    self._fresh = False                   # and was since the last such press, or since the data came; or openpilot drove until now
    self._drove = False                   # openpilot did, as of the last reading
    self._pulls: deque[tuple[float, float, float]] = deque()    # the speeds over the last PULL_S, and the cluster's
    self._recent: deque[HudLaunchInput] = deque()   # the good readings since before a press now being made sure of
    self._from: HudLaunchInput | None = None        # the last good one before this one, which is good too; else None
    self._doubt = -1e9                    # when a reading last was not to be trusted
    self._began = 0.0                     # when the run shown began, also after its end

  def _begin(self, moment: float) -> None:
    self.phase, self.run, self._began = RUN, self.run + 1, moment
    self.passing, self.passed = {}, {}

  def results(self) -> list[Result]:
    """What the run shown has come to so far."""
    if self.phase not in (RUN, DONE):
      return []
    goals = self._goals
    if self.from_mps is None:
      times = [("0", goals.first_text, goals.first, self.record.first_s), ("0", goals.final_text, goals.final, self.record.final_s)]
    else:
      times = [(p.low_text, p.high_text, p.high - p.low, took) for p, took in self.passed.items()]
    known = (self.from_mps is not None or self.record.off_s <= OFF_SHOWN_S) and self._doubt < self._began
    return [Result(low, high, f"{low}-{high} {goals.unit}", took, known and took * PULL_MAX >= gain)
            for low, high, gain, took in times if took is not None]

  def elapsed(self, now: float) -> float:
    if self.phase != RUN:
      return 0.0
    if self._eased is not None and self._start is not None:
      return self._eased[0] - self._start
    return max(0.0, now - self._start_here)

  def need(self, percent: int) -> None:
    """How far down the accelerator has to be to bring it up, and what stands for that where the car does not say."""
    self._hard_gas = percent / 100.0 + 1e-4    # carState's 40 % is a Float32's 0.400000006
    self._hard_pull = PULL_MPS2 - (HARD_GAS - percent / 100.0) * PULL_PER_GAS

  def _clear(self) -> None:
    self.phase = OFF
    self._both = self._start = self._prev = self._eased = self._pressed = None
    self._off = self._fresh = self._deep = self._drove = False
    self._stood = self._doubt = -1e9   # by a clock that may have changed
    self._pulls.clear()
    self._recent.clear()

  @property
  def start(self) -> float | None:
    """When the run began, or the start that may still turn into one."""
    return self._start

  def update(self, reading: HudLaunchInput | None, gear: str, now: float, goals: Goals = METRIC) -> None:
    if goals is not self._goals:    # the units were changed: what was timed is not to these goals
      self._goals = goals
      self._clear()
    if reading is not None:
      self._tells = bool(reading.gas) or (self._tells and reading.car == self._car)
      self._car = reading.car
    if gear in ("P", "R", "N") or (reading is not None and reading.engaged):
      self._clear()
      self._drove = reading is not None and reading.engaged
      return
    prev = self._prev
    if prev is not None and reading is not None and reading.car != prev.car:
      self._clear()                 # what one car began is not another's
      prev = None
    if reading is None or (prev is not None and reading.t_s == prev.t_s):
      if now - self._seen > STALE_S:
        self._clear()
    else:
      self._seen = now
      if prev is not None and not 0.0 < reading.t_s - prev.t_s <= STALE_S:
        self._clear()               # a gap, or another clock: nothing across it can be timed
        prev = None
      if reading.standing:
        self._stood = reading.t_s
      if prev is not None:
        self._step(prev, reading, gear, now)
      else:                         # the first one may already say that the foot is off it
        self._off = self._fresh = not reading.gas_on or (reading.gas is not None and reading.gas < ROLL_EASE_GAS)
        # Drivers step on it first and disengage with the foot down (user, 2026-12-31, twice): far down after that it counts
        self._fresh = self._fresh or self._drove
        self._drove = False
      self._prev = reading
    if self.phase in (DONE, STOPPED) and now >= self._until:
      self.phase = OFF

  def _step(self, prev: HudLaunchInput, at: HudLaunchInput, gear: str, now: float) -> None:
    moment = (prev.t_s + at.t_s) * 0.5          # of a pedal that changed between the two
    since, until = max(moment, at.t_s - EDGE_S), min(moment, prev.t_s + EDGE_S)   # for how long it was held
    both = at.gas_on and at.brake_on and at.standing and gear == "D"
    if at.gas is not None:
      self._deep = at.gas > self._hard_gas or (self._deep and at.gas >= self._hard_gas - ARMED_LESS - 2e-4)
    self._deep = self._deep and both
    both = both and (self._deep or (at.gas is None and not self._tells))
    known = at.gas is not None or not self._tells
    if both and self._both is None:
      self._both = since
    if both and known:
      self._held = at.t_s
    if known:
      self._told = at.t_s
    if self._both is not None and min(at.t_s if both else until, self._held + EDGE_S) - self._both >= READY_HOLD_S:
      self.phase, self._start, self._ready = READY, None, at.t_s
      self.from_mps = self._eased = None
    if not both:
      self._both = None

    if not self._recent:
      self._recent.append(prev)
    good = self._recent[-1]
    self._from = None if self._jumped(good, at) else good
    if self._from is not None:
      self._recent.append(at)
      while len(self._recent) > 2 and at.t_s - self._recent[1].t_s > PULL_S + ROLL_HOLD_S + STALE_S:
        self._recent.popleft()
    if self._from is None or not at.speed_sure:
      self._doubt = at.t_s
    pressed = self._press(prev, at, gear, moment)
    if self.phase == RUN and self.from_mps is not None:
      self._roll(prev, at, moment, now)
      return

    if self.phase == RUN:
      if not at.gas_on and self._lifted is None:
        self._lifted = since
      if self._lifted is not None and (until if at.gas_on else at.t_s) - self._lifted > LIFT_S + 1e-6:
        self.record = self._measure(at, self.record)   # it may still have rolled past a goal
        self._end(at, now)
      elif at.gas_on:
        self._lifted = None

    go = at.gas_on and not at.brake_on
    if (go and not (prev.gas_on and not prev.brake_on) and self.phase != RUN and gear == "D" and
        (prev.standing or (at.t_s - self._stood <= ROLL_S and at.speed_mps <= ROLL_MPS))):
      self._start, self._start_here = moment, now - (at.t_s - moment)
      self._speeds.clear()
      self._lifted = None
      run = Record(off_s=at.t_s - moment)
      if self.phase == READY:
        self._begin(moment)
    elif self._start is None:
      if pressed is not None:
        self._begin(pressed.t_s)
        self.record, self._eased = Record(off_s=pressed.off_s), None
        self._start, self.from_mps = pressed.t_s, pressed.mps
        self._start_here = now - (at.t_s - self._start)
        if self._stood >= pressed.t_s - EDGE_S:   # it still stood, a little pedal long down: that is a start
          self.from_mps = self._lifted = None
        else:                       # what it went past while the press was being made sure of
          for one, two in zip(self._recent, list(self._recent)[1:], strict=False):
            if two.t_s > pressed.t_s:
              self._pass(one, two)
      elif self.phase == READY and at.t_s - self._ready > READY_KEEP_S:
        self.phase = OFF
      return
    else:
      run = self.record if self.phase == RUN else self._hidden
    run = self._measure(at, run)
    ran = at.t_s - self._start
    if self.phase != RUN:
      if not go or ran > HARD_WITHIN_S:   # an everyday start
        self._start = None
        return
      self._hidden = run
      if not self._hard(at):
        return
      self._begin(self._start)
      self.from_mps = None
    self.record = run
    if run.final_s is not None or at.brake_on or ran > MAX_RUN_S or (ran > NO_MOVE_S and at.speed_mps < 1.0 * KPH):
      self._end(at, now)

  def _press(self, prev: HudLaunchInput, at: HudLaunchInput, gear: str, moment: float) -> Press | None:
    """The accelerator far down and kept there: told once for each time."""
    press = Press(moment, (shown_mps(prev) + shown_mps(at)) * 0.5, at.t_s - moment, at.t_s)
    if not at.gas_on or at.brake_on or gear != "D":   # the brake alone says nothing of the foot on the accelerator
      hard, self._off = False, not at.gas_on or (at.gas is not None and at.gas < ROLL_EASE_GAS)
      self._pulls.clear()
    elif at.gas is not None:
      hard, self._off = at.gas > self._hard_gas, at.gas < ROLL_EASE_GAS
    elif self._tells:
      if at.t_s - self._told > STALE_S:
        self._pressed = None
      return None
    else:
      pull, less = self._pull(at), min(1.0, ROLL_PULL_MPS / max(at.speed_mps, 0.1))
      hard, self._off = pull is not None and pull >= self._hard_pull * less, pull is not None and pull < PULL_EASE_MPS2 * less
      if hard:                      # it began somewhere in these PULL_S
        press = Press(self._pulls[0][0], self._pulls[0][2], PULL_S * 0.5, at.t_s)
    self._fresh = self._fresh or self._off
    self._pressed = (self._pressed or press) if hard and self._fresh else None
    if self._pressed is None or at.t_s - self._pressed.seen_s < ROLL_HOLD_S - 1e-6:
      return None
    press, self._pressed, self._fresh = self._pressed, None, False
    return press

  def _pull(self, at: HudLaunchInput) -> float | None:
    """How hard it pulled over the last PULL_S (m/s^2); None until there is that much of it."""
    line = self._pulls
    if line and at.speed_mps - line[-1][1] > PULL_STEP + PULL_MAX * (at.t_s - line[-1][0]):
      line.clear()
    line.append((at.t_s, at.speed_mps, shown_mps(at)))
    while at.t_s - line[0][0] > PULL_S and at.t_s - line[1][0] >= PULL_S:
      line.popleft()
    took = at.t_s - line[0][0]
    return (at.speed_mps - line[0][1]) / took if took >= PULL_S - 1e-6 else None

  def _roll(self, prev: HudLaunchInput, at: HudLaunchInput, moment: float, now: float) -> None:
    """A run on the move goes on until the foot has been off for LIFT_S, and lasted until it eased."""
    if self._eased is None and self._off:
      self._eased = moment, (shown_mps(prev) + shown_mps(at)) * 0.5
    away = self._eased is not None and (at.t_s if self._off else moment) - self._eased[0] > LIFT_S + 1e-6
    if not self._off and not away:
      self._eased = None
    if self._from is not None:
      self._pass(self._from, at)
    if at.brake_on or at.t_s - self._start > MAX_RUN_S or away:
      ended, self.to_mps = self._eased or (at.t_s, shown_mps(at))
      self.phase, self._until, self.stopped_s = DONE, now + RESULT_S, ended - self._start
      self._start = self._eased = None

  @staticmethod
  def _jumped(prev: HudLaunchInput, at: HudLaunchInput) -> bool:
    was, now = shown_mps(prev), shown_mps(at)
    return abs(now - was) > (PULL_STEP if min(was, now) < PULL_STEP else JUMP_MPS) + PULL_MAX * (at.t_s - prev.t_s)

  def _pass(self, prev: HudLaunchInput, at: HudLaunchInput) -> None:
    """The speeds of the passes it came up to between two readings, with the foot still down; each once in a run."""
    until = math.inf if self._eased is None else self._eased[0] - self._start
    for each in self._goals.passes:
      if each in self.passed:
        continue
      high, low = (self._crossed(prev, at, goal) for goal in (each.high, each.low))
      if high is not None and high <= until and each in self.passing:
        self.passed[each] = high - self.passing[each]
      if not each.low <= shown_mps(at) < each.high:
        self.passing.pop(each, None)
      elif low is not None and low <= until:
        self.passing[each] = low

  def _hard(self, at: HudLaunchInput) -> bool:
    if at.gas is not None:
      return at.gas > self._hard_gas
    if self._tells:
      return False
    line = self._speeds
    if line and at.speed_mps - line[-1][1] > PULL_STEP + PULL_MAX * (at.t_s - line[-1][0]):
      self._start = None
      return False
    line.append((at.t_s, at.speed_mps))
    while at.t_s - line[0][0] > PULL_S and at.t_s - line[1][0] >= PULL_S:
      line.popleft()
    took = at.t_s - line[0][0]
    return took >= PULL_S - 1e-6 and self._hard_pull <= (at.speed_mps - line[0][1]) / took

  def _measure(self, at: HudLaunchInput, run: Record) -> Record:
    """The run after the next reading: when it passed a goal on the way to it."""
    goals, was = self._goals, self._from
    if was is None:
      return run
    return replace(run, first_s=self._crossed(was, at, goals.first) if run.first_s is None else run.first_s,
                   final_s=self._crossed(was, at, goals.final) if run.final_s is None else run.final_s)

  def _crossed(self, prev: HudLaunchInput, at: HudLaunchInput, goal: float) -> float | None:
    """How long after the start it came up to a speed, if it did between these two readings."""
    was, now = shown_mps(prev), shown_mps(at)
    if not was < goal <= now:
      return None
    return prev.t_s + (at.t_s - prev.t_s) * (goal - was) / (now - was) - self._start

  def _end(self, at: HudLaunchInput, now: float) -> None:
    self.phase, self._until = STOPPED if self.record.first_s is None else DONE, now + RESULT_S
    self.stopped_s = at.t_s - self._start
    self._start = self._pressed = None
    self._fresh = self._off               # the press that made this run does not begin one on the move


# --- the best times ----------------------------------------------------------------------------------------------------
BESTS_FILE = "cluster_sport_bests.json"
JETSON_STATE = Path("/var/lib/hl-cluster")      # hl-cluster.service's


def bests_path() -> Path | None:
  """Where the machine that draws keeps them: a Jetson or the comma; None on any other."""
  if JETSON_STATE.is_dir():
    return JETSON_STATE / BESTS_FILE
  if Path("/data/openpilot").is_dir():
    return Path(os.environ.get("CARROT_DATA_DIR", "/data/carrot")) / "state" / BESTS_FILE
  return None


class Bests:
  """The best time of each car over each span, kept in a file: {car: {"0-100 km/h": 6.67}}."""

  def __init__(self, path: Path | None = None) -> None:
    self._path, self._lock = path, threading.Lock()
    self._cars: dict[str, dict[str, float]] = {}
    try:
      told = json.loads(path.read_text(encoding="utf-8")) if path is not None else {}
      for car, bests in told.items():
        self._cars[car] = {key: float(took) for key, took in bests.items() if 0.0 < float(took) < MAX_RUN_S}
    except (OSError, ValueError, TypeError, AttributeError):
      pass                          # none yet, or not to be read: they begin anew

  def get(self, car: str, key: str) -> float | None:
    return self._cars.get(car, {}).get(key)

  def offer(self, car: str, key: str, seconds: float) -> None:
    best = self.get(car, key)
    if not car or (best is not None and hundredths(seconds) >= hundredths(best)):
      return
    self._cars.setdefault(car, {})[key] = hundredths(seconds) / 100.0   # as the screen shows it
    if self._path is not None:      # aside: no frame waits for the disk
      threading.Thread(target=self._write, daemon=True).start()

  def _write(self) -> None:
    with self._lock:
      try:
        text = json.dumps({car: dict(bests) for car, bests in self._cars.copy().items()})
        self._path.parent.mkdir(parents=True, exist_ok=True)
        fresh = self._path.with_suffix(".tmp")
        with fresh.open("w", encoding="utf-8") as f:
          f.write(text)
          f.flush()
          os.fsync(f.fileno())
        os.replace(fresh, self._path)
      except OSError as exc:
        print(f"sport screen: its best times could not be kept: {exc}", flush=True)


# --- the screen --------------------------------------------------------------------------------------------------------
# All in panel px (1920 x 480). Sizes are the em of the slanted figures (cluster_sport_draw), whose capitals and digits
# are CAP of it tall.
SPORT_S = 0.3
CRITICAL = 2                # selfdriveState.alertStatus
CAP = 0.7272

MID_CY = L3.PANEL_H * 0.5 + 16.0   # a little low, away from the turn pill (user)
SPEED_CX, SPEED_SIZE = L3.DESIGN_W * 0.5, 264.0
SPEED_GAP = 12.0            # under the turn pill's tab or an alert banner, which push the speed down
SPEED_FLOOR = 456.0         # and it gets smaller rather than lower than this
SIDE_GAP = 12.0             # from the speed to its unit and the gear, which belong to it (user)
UNIT_DX, UNIT_DY, UNIT_SIZE = 5.0, -80.0, 28.0
GEAR_DY, GEAR_SIZE = 73.0, 64.0
HINT_CY, HINT_GAP, HINT_LAST, HINT_SIZE = MID_CY + 168.0, 32.0, 440.0, 28.0

G_CX, G_R, G_FULL = 182.0, 92.0, 0.6     # g at the rim
G_TRAIL_S = 0.7
G_X = G_CX + G_R + 36.0
G_CY, G_SIZE = MID_CY - 10.0, 66.0
G_UNIT_CY, G_UNIT_SIZE = MID_CY + 1.0, 28.0
G_PEAK_CY, G_PEAK_SIZE = MID_CY + 43.0, 26.0
G_READING_S, G_FOLLOW_S = 0.1, 0.05      # the speed's steps smoothed out, then the frames between two readings
G_TEXT_S = 0.1                           # the figure changes this often at most

TIME_RIGHT = L3.CLOCK_RIGHT
GOAL_CY, GOAL_SIZE = MID_CY - 76.0, 28.0
TIME_CY, TIME_SIZE = MID_CY - 8.0, 96.0
FIRST_CY, FIRST_SIZE, LINE_H = MID_CY + 58.0, 26.0, 36.0
WAITING: Color = (255, 255, 255, 120)
REACHED: Color = L3.SIGNAL_GREEN         # the time from the moment the last goal is passed

# The whole panel is the engine's tachometer: a needle as slanted as the figures runs over it from the left, lights up
# what it has passed, and the red zone waits at the right from the start (user). The zone starts where the driving
# layout's shift light ends (L3.SHIFT_RPMS); floored, the Traverse was told to leave 1st at 6085 rpm and peaked at 6560.
REV_LIMIT, REV_LIMIT_DIESEL = L3.SHIFT_RPMS[-1], L3.SHIFT_RPMS_DIESEL[-1]
TACH_X, TACH_W = -40.0, 1960.0           # 0 rpm and how far the scale runs, on the figures' middle line
TACH_ZONE = 0.80                         # the share of it under the red zone
TACH_FOLLOW_S, TACH_TRAIL_S = 0.05, 0.20 # the needle, and the light that falls behind it after a change up
# the needle's and the light's colour, by the share of the way to the red zone
TACH_TONES = ((0.80, (255, 255, 255)), (0.90, (255, 132, 72)), (0.97, (255, 44, 34)))
TACH_FILLS = ((0.78, (178, 194, 226)), (0.90, (236, 72, 48)), (0.97, (240, 26, 24)))
# With the needle in it the red zone flashes, not the whole panel, which glared (user): three times a second at most, more
# is a risk to photosensitive eyes.
REV_BLINK_S, REV_BLINK_LOW = 0.17, 0.38
FLASH_IN_S, FLASH_OUT_S = 0.03, 0.06
# The car's own lamp for it, at the gear's height on the other side of the speed. As a lamp does it stays where it is,
# clear of the widest speed. It blinks as long as a wheel spins, and long enough to be seen after a short spin.
SPIN_CX, SPIN_SIZE = 640.0, 64.0
SPIN_AMBER: Color = (255, 184, 28, 255)
SPIN_BLINK_S, SPIN_SHOWN_S = 0.2, 0.8
READY_PULSE_S = 1.85
# "shift now": at the light's end, or once the transmission itself was told to go up and the engine is within this of it
SHIFT_SOON_RPM = 1000.0
SHIFT_SETTLE_S = 0.45                    # not right after a change, while the engine's speed still falls
SHIFT_FADE_S = 0.06
TOP_GEAR = 9                # a guess goes no further: a 10-speed says itself when it goes there
GEAR_IN_S, BURST_S = 0.2, 0.55           # a new gear slides in, and light runs outwards when it is a higher one

ARROW, HINT, PEAK, UNSURE, SINCE = " → ", "브레이크를 떼면 시작", "최대 ", "초", ("km/h부터", "mph부터")
BEST, NEW_BEST = "최고 ", "신기록"
CODEPOINTS = frozenset(map(ord, "".join((ARROW, HINT, PEAK, UNSURE, *SINCE, BEST, NEW_BEST, "±+-"))))


@dataclass(frozen=True)
class SportView:
  progress: float = 0.0            # 0 the driving layout, 1 this screen
  phase: str = OFF
  goal: str = ""                   # over the time: 0 to what; on the move from what, and once it is over to what
  time: str = ""
  reached: bool = False            # the last goal
  first: str = ""                  # under it: the first goal's time on the way to the last, how far off the start may be
  g: tuple[float, float] = (0.0, 0.0)    # where the dot stands: right, down; 1 is the rim
  trail: tuple[tuple[float, float, float], ...] = ()   # where it was (the same) and how old that is, 0 to 1
  g_text: str = "0.00"
  g_peak: str = ""
  lever: str = ""
  gear: str = ""
  gear_in: float = 1.0
  next_gear: str = ""
  shift: float = 0.0               # how much of next_gear shows
  tach: float | None = None        # where the needle stands, 0 to 1 of the scale; None on a car without an engine
  tach_trail: float = 0.0          # the light that still falls behind it
  limit: float = REV_LIMIT         # rpm at the red zone
  rev_full: bool = False           # in the red zone
  pulse: float = 1.0               # of what blinks there
  flash: float = 0.0               # of the red zone
  flash_n: int = 0                 # which one it is
  ready: float = 0.0               # the light at both ends that waits with the driver
  burst: float = 1.0               # 0 to 1 of a change up
  best: str = ""                   # by the time: this car's best over the same span, and how far off it this one is
  best_new: bool = False           # it is this one
  best_last: bool = False          # under `first`: there was none to begin with
  spin: float = 0.0                # how much of the lamp for a spinning wheel shows

  @property
  def driving(self) -> float:
    return RV.driving_share(self.progress)

  @property
  def alpha(self) -> float:
    return RV.screen_share(self.progress)


def hundredths(seconds: float) -> int:
  """Cut, not rounded: a running clock never shows one it has not reached."""
  return math.floor(max(0.0, seconds) * 100.0 + 1e-6)


def seconds_text(seconds: float) -> str:
  return f"{hundredths(seconds) / 100.0:.2f}"


def speed_place(nav: float, has_next: bool, alert: float, alert_h: float) -> tuple[float, float]:
  """The speed's middle and how large it is (1: SPEED_SIZE): in its place, or as far down as the turn pill (nav:
  how much of it shows) and an alert banner (likewise) need. It moves as they come and go."""
  def share(bottom: float, shown: float) -> float:
    return MID_CY - SPEED_SIZE * CAP * 0.5 + max(0.0, bottom + SPEED_GAP - (MID_CY - SPEED_SIZE * CAP * 0.5)) * shown
  pill = L3.CONTENT_Y + L3.TBT_Y + L3.TBT_H + (L3.NEXT_TAB_H if has_next else 0.0)
  top = max(share(pill, nav), share(L3.alert_top(L3.DESIGN_W, nav, has_next) + alert_h, alert))
  scale = min(1.0, (SPEED_FLOOR - top) / (SPEED_SIZE * CAP))
  return top + SPEED_SIZE * CAP * scale * 0.5, scale


def hint_place(speed_cy: float, scale: float) -> float | None:
  """Under the speed; nowhere when that is on the panel's edge."""
  cy = max(HINT_CY, speed_cy + SPEED_SIZE * CAP * scale * 0.5 + HINT_GAP)
  return cy if cy <= HINT_LAST else None


def next_gear(gear: int, told: int, rpm: float | None, since_change: float, limit: float) -> int:
  """The gear to change up to now, or 0."""
  if not gear or rpm is None or since_change <= SHIFT_SETTLE_S:
    return 0
  if told > gear:       # it may skip one
    return told if rpm > limit - SHIFT_SOON_RPM else 0
  return gear + 1 if rpm >= limit and gear < TOP_GEAR else 0


class GMeter:
  """The car's g as a ball on a plate: it rolls down when the car speeds up and left when it turns right."""

  def __init__(self) -> None:
    self._prev: HudLaunchInput | None = None
    self._along = 0.0                     # speeding up +, from the timed speeds
    self.at = (0.0, 0.0)                  # right, down
    self.total = 0.0
    self._trail: deque[tuple[float, float, float]] = deque()
    self.text, self._text_at = "0.00", -1e9

  def update(self, reading: HudLaunchInput | None, now: float, dt: float) -> None:
    prev, self._prev = self._prev, reading
    if reading is None or (prev is not None and not 0.0 <= reading.t_s - prev.t_s <= STALE_S):
      self._along = 0.0
    elif prev is not None and reading.t_s > prev.t_s:
      gap = reading.t_s - prev.t_s
      self._along += ((reading.speed_mps - prev.speed_mps) / gap / G - self._along) * (1.0 - math.exp(-gap / G_READING_S))
    to = (-(reading.lateral_g or 0.0), self._along) if reading is not None else (0.0, 0.0)
    self.at = tuple(RV.follow(at, end, dt, G_FOLLOW_S, 0.002) for at, end in zip(self.at, to, strict=True))
    self.total = math.hypot(*self.at)
    if now - self._text_at >= G_TEXT_S - 1e-6 or now < self._text_at:
      self.text, self._text_at = f"{self.total:.2f}", now
    self._trail.append((now, *self.place()))
    while now - self._trail[0][0] > G_TRAIL_S or self._trail[0][0] > now:
      self._trail.popleft()

  def place(self) -> tuple[float, float]:
    scale = 1.0 / max(G_FULL, math.hypot(*self.at))
    return self.at[0] * scale, self.at[1] * scale

  def trail(self, now: float) -> tuple[tuple[float, float, float], ...]:
    return tuple((x, y, (now - t) / G_TRAIL_S) for t, x, y in self._trail)


def tach_tone(stops, tach: float) -> tuple[int, int, int]:
  """The colour of the needle (TACH_TONES) or its light (TACH_FILLS) this far along the scale."""
  at = tach / TACH_ZONE
  (from_at, tone), *rest = stops
  for to_at, to in rest:
    if at <= to_at:
      share = max(0.0, (at - from_at) / (to_at - from_at))
      return tuple(round(p + (q - p) * share) for p, q in zip(tone, to, strict=True))
    from_at, tone = to_at, to
  return tone


class SportAnimator:
  def __init__(self, bests: Bests | None = None) -> None:
    self.timer = LaunchTimer()
    self.meter = GMeter()
    self._bests, self._car = bests or Bests(), ""
    self._run = 0
    self._was: dict[str, tuple[Result, float | None]] = {}   # of the run shown: each as it came, and the best before it
    self._spins, self._spin_t, self._spin_until, self._spin_at, self._spin = 0, -1e9, -1e9, -1e9, 0.0
    self._last: float | None = None
    self._progress = 0.0
    self._view = SportView()
    self._start: float | None = None
    self._running = False
    self._run_peak = self._peak = 0.0     # the highest g since the start now followed, and of the run shown
    self._rpm: float | None = None        # None on a car that never told it
    self._trail = self._flash = self._shift = 0.0
    self._lit, self._pulse, self._flash_n = False, 1.0, 0
    self._full = False                    # in the red zone
    self._flash_at = -1e9                 # when the last flash began
    self._limit = REV_LIMIT
    self._gear, self._next = 0, 0
    self._changed = self._up = -1e9       # when the gear last changed, and to a higher one

  def update(self, state: ClusterUiState, now: float, is_metric: bool = True) -> SportView:
    dt = 0.0 if self._last is None else min(L3.MAX_DT_S, max(0.0, now - self._last))
    self._last = now
    timer, goals, reading = self.timer, METRIC if is_metric else IMPERIAL, state.launch
    timer.update(reading, RV.gear_slot(state), now, goals)
    self.meter.update(reading, now, dt)
    self._compare(timer, reading)
    self._keep_peak(timer)
    self._engine(state, reading, now, dt)
    self._wheels(reading, now, dt)
    shown = timer.phase != OFF and (state.alert is None or state.alert.status < CRITICAL)
    self._progress = L2.approach(self._progress, 1.0 if shown else 0.0, dt, SPORT_S)
    if self._progress <= 0.0:
      self._view = SportView()
    elif timer.phase == OFF:              # going: what it last said, fading
      self._view = replace(self._view, progress=self._progress)
    else:
      self._view = self._content(timer, state, now, goals)
    return self._view

  def _compare(self, timer: LaunchTimer, reading: HudLaunchInput | None) -> None:
    """Each result of the run against the best there was before it, which it then may be itself."""
    if reading is not None:
      self._car = reading.car
    if timer.run != self._run:
      self._run, self._was = timer.run, {}
    for result in timer.results():
      if result.key in self._was:
        continue
      self._was[result.key] = result, self._bests.get(self._car, result.key)
      if result.sure:
        self._bests.offer(self._car, result.key, result.seconds)

  def _best(self, key: str) -> tuple[str, bool, bool]:
    """SportView's best, best_new and best_last."""
    if key not in self._was:
      return "", False, False
    result, before = self._was[key]
    if not self._car or (before is None and not result.sure):
      return "", False, False
    if before is None:
      return NEW_BEST, True, True
    off = (hundredths(result.seconds) - hundredths(before)) / 100.0
    if not result.sure:
      return BEST + seconds_text(before), False, False
    return (f"{NEW_BEST}  {off:+.2f}", True, False) if off < 0.0 else (f"{BEST}{seconds_text(before)}  {off:+.2f}", False, False)

  def _wheels(self, reading: HudLaunchInput | None, now: float, dt: float) -> None:
    if reading is None:
      self._spins = 0
    elif reading.t_s != self._spin_t:
      self._spin_t = reading.t_s
      spins = reading.gas_on and not reading.brake_on and reading.spin_mps >= (SPIN_OFF if self._spins > 1 else SPIN_ON)
      self._spins = self._spins + 1 if spins else 0
    if now < self._spin_at:         # this screen's clock went back
      self._spin_at = self._spin_until = -1e9
    if reading is not None and reading.brake_on:
      self._spin_until = -1e9
    elif self._spins > 1:           # one reading alone may be a slip of the sensors
      self._spin_until = now + SPIN_SHOWN_S
    if now < self._spin_until and now - self._spin_at >= 2.0 * SPIN_BLINK_S:
      self._spin_at = now
    self._spin = RV.follow(self._spin, 1.0 if now - self._spin_at < SPIN_BLINK_S else 0.0, dt, 0.03, 0.02)

  def _keep_peak(self, timer: LaunchTimer) -> None:
    """From the start on, also before that brought the screen up; braking after the run is not its."""
    running, self._running = self._running, timer.phase == RUN
    reached = running and timer.phase == DONE and timer.record.final_s is not None   # the last goal, just now: still its
    if timer.start is not None and timer.start != self._start:
      self._run_peak = 0.0
    self._start = timer.start
    if self._start is not None or reached:
      self._run_peak = max(self._run_peak, self.meter.total)
    if self._running or reached:
      self._peak = self._run_peak
    elif timer.phase == READY:
      self._peak = 0.0

  def _engine(self, state: ClusterUiState, reading: HudLaunchInput | None, now: float, dt: float) -> None:
    gear, told = (reading.gear, reading.gear_told) if reading is not None else (0, 0)
    if gear != self._gear:
      if gear and self._gear:
        self._changed = now
        if gear > self._gear:
          self._up = now
      self._gear = gear
      self._shift = 0.0
    info = state.vehicle_info
    rpm = getattr(info, "engine_rpm", None)
    if self._rpm is not None or rpm is not None:   # none any more: the engine stands (auto stop)
      self._rpm = rpm if self._rpm is None else RV.follow(self._rpm, rpm or 0.0, dt, TACH_FOLLOW_S, 5.0)
    self._limit = limit = REV_LIMIT_DIESEL if getattr(info, "diesel", False) else REV_LIMIT
    at = self._rpm or 0.0
    self._trail = max(at, RV.follow(self._trail, at, dt, TACH_TRAIL_S, 20.0))
    self._full = at >= limit - (L3.SHIFT_HYSTERESIS_RPM if self._full else 0.0)
    if now < self._flash_at:        # this screen's clock went back
      self._flash_at = -1e9
    if self._full and now - self._flash_at >= 2.0 * REV_BLINK_S:
      self._flash_n += 1
      self._flash_at = now          # and it goes to its end, however often the engine leaves the zone and comes back
    since = now - self._flash_at
    self._lit, self._pulse = since < REV_BLINK_S, REV_BLINK_LOW if REV_BLINK_S <= since < 2.0 * REV_BLINK_S else 1.0
    self._flash = RV.follow(self._flash, 1.0 if self._lit else 0.0, dt, FLASH_IN_S if self._lit else FLASH_OUT_S, 0.02)
    wanted = next_gear(self._gear, told, self._rpm, now - self._changed, limit)
    if wanted:
      self._next = wanted
    self._shift = RV.follow(self._shift, 1.0 if wanted else 0.0, dt, SHIFT_FADE_S, 0.02)

  def _content(self, timer: LaunchTimer, state: ClusterUiState, now: float, goals: Goals) -> SportView:
    phase, record, reached = timer.phase, timer.record, goals.final_text
    seconds, first, goal, results = 0.0, [], "", timer.results()
    done = results[-1] if results and (phase == DONE or timer.from_mps is not None) else None
    if timer.from_mps is not None:        # on the move
      metric = goals is METRIC
      since, to = (L3.round_half_up(mps / (KPH if metric else MPH)) for mps in (timer.from_mps, timer.to_mps))
      seconds, goal = (timer.elapsed(now), f"{since} {SINCE[not metric]}") if phase == RUN else (timer.stopped_s, f"{since}{ARROW}{to}")
      whole = f"{goal}  {seconds_text(seconds)}"
      if done is not None:                # what it came between two speeds of its own accord goes before the whole press
        seconds, goal = done.seconds, f"{done.low_text}{ARROW}{done.high_text}"
        if len(results) > 1:
          first.append(f"{results[0].low_text}{ARROW}{results[0].high_text}  {seconds_text(results[0].seconds)}")
        elif phase == DONE:
          first.append(whole)
      if phase == RUN and timer.passing:
        each, since_s = min(timer.passing.items(), key=lambda item: item[1])
        first = [f"{each.low_text}{ARROW}{each.high_text}  {seconds_text(timer.elapsed(now) - since_s)}"]
    elif phase == RUN:
      seconds = timer.elapsed(now)
    elif phase == STOPPED:
      seconds = timer.stopped_s
    elif phase == DONE:
      if record.final_s is not None:
        seconds = record.final_s
      else:
        seconds, reached = record.first_s, goals.first_text
    if timer.from_mps is None and phase in (RUN, DONE) and record.first_s is not None and reached != goals.first_text:
      first.append(f"0{ARROW}{goals.first_text}  {seconds_text(record.first_s)}")
    if phase == DONE and record.off_s > OFF_SHOWN_S and (timer.from_mps is None or done is None):
      first.append(f"±{math.ceil(record.off_s * 10.0 - 1e-6) / 10.0:.1f}{UNSURE}")   # never less than it may be
    best, best_new, best_last = "", False, False
    if done is not None:
      best, best_new, best_last = self._best(done.key)
    elif timer.from_mps is None and phase in (READY, RUN):   # what there is to beat
      mark = self._bests.get(self._car, f"0-{goals.final_text} {goals.unit}")
      best = "" if mark is None else BEST + seconds_text(mark)
    scale = TACH_ZONE / self._limit
    lever = L2.gear_letter(state.gear_text)
    return SportView(
      self._progress, phase, goal or f"0{ARROW}{reached}", seconds_text(seconds),
      done is not None if timer.from_mps is not None else phase == DONE and record.final_s is not None, "  ".join(first),
      self.meter.place(), self.meter.trail(now), self.meter.text,
      f"{PEAK}{self._peak:.2f}" if self._peak > 0.05 else "",
      lever if lever.isascii() and lever.isalpha() else "D", str(self._gear) if self._gear else "",
      min(1.0, (now - self._changed) / GEAR_IN_S), str(self._next) if self._next else "", self._shift,
      None if self._rpm is None else min(1.0, self._rpm * scale), min(1.0, self._trail * scale), self._limit, self._full,
      self._pulse, self._flash, self._flash_n,
      0.675 + 0.325 * math.sin(now / READY_PULSE_S * 2.0 * math.pi) if phase == READY else 0.0,
      min(1.0, (now - self._up) / BURST_S), best, best_new, best_last, self._spin)
