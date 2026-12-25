"""HUD layout 3's sport screen: a full-throttle start and its times, pure logic (no raylib).

Standing in D, both pedals down arm it: the screen comes up and waits, and the moment the brake is let go the clock
runs. Flooring the accelerator from a standstill without the brake brings it up as well, timed from that press. Either
way the start is the same moment: the accelerator is down and the brake is not. The clock stops at 100 km/h; 0-60,
60-100, the highest acceleration and the distance come with it. Lifting off or braking before that ends the run, with
0-60 as its result if it got there. In P, R and N, and while a critical alert is up, the driving layout shows.

Accuracy. The panel draws 30 frames a second and a Jetson gets the car 20 times a second, so nothing is timed by
frames: every time comes from carState's own stamp on the comma's clock, and a speed is crossed where the line between
the two readings around it crosses. A pedal has no such line; its moment is the middle between the two readings, at
most half their distance off: 25 ms at 20 a second. At ClusterHudFps 5, or when readings go missing just then, it is
more, and the result says how much.

Speed. The car's real one, from the wheels: on the Traverse they agree with GPS within 0.13 % from 30 to 125 km/h (3865
steady moments of its Dec 2026 logs), while its cluster, and this layout's number, read 5 km/h more from 50 on.
The slower axle counts. In the one full-throttle start on record (00000312--24, 2026-12-17) the front wheels spun: at
45.7 s the mean of all four said 56.7 km/h, the rear axle 48.8, and carState.aEgo peaked at 10.2 m/s2 where the car did
about 4.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace
from functools import lru_cache

try:
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_reverse as RV
  from cluster_models import ClusterUiState, HudLaunchInput
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_reverse as RV
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState, HudLaunchInput

Color = tuple[int, int, int, int]
G = 9.80665
KPH = 1.0 / 3.6
MPH = 1.609344 / 3.6

# --- the car's readings ------------------------------------------------------------------------------------------------
# carState.gas is 0..1 on a GM until it has a comma pedal (gas interceptor); then it is that board's reading: 12.8 at
# rest, 323.4 on the floor (Traverse logs of Dec 2026).
PEDAL_REST, PEDAL_FLOOR = 12.84, 323.4
GAS_UNIT_MAX = 1.5


def gas_fraction(gas: float | None, brand: str) -> float | None:
  """None for a brand whose unit is not known here (a Honda's is 0..255): only both pedals bring the screen up there."""
  if gas is None or not math.isfinite(gas) or brand not in ("gm", "hyundai"):
    return None
  if brand == "gm" and gas > GAS_UNIT_MAX:
    gas = (gas - PEDAL_REST) / (PEDAL_FLOOR - PEDAL_REST)
  return max(0.0, min(1.0, gas))


def ground_speed(wheels: tuple[float, float, float, float], mean: float) -> float:
  """The slower axle's speed (fl, fr, rl, rr), also while it stands and the other one spins; the car's mean only when no
  wheel reports."""
  return min(wheels[0] + wheels[1], wheels[2] + wheels[3]) * 0.5 if any(wheels) else mean


def launch_input(car_state, t_s: float, brand: str) -> HudLaunchInput | None:
  """From a carState and the time it was stamped."""
  try:
    wheels = car_state.wheelSpeeds
    speed = ground_speed((wheels.fl, wheels.fr, wheels.rl, wheels.rr), car_state.vEgoRaw)
    if not math.isfinite(speed) or not math.isfinite(t_s):
      return None
    return HudLaunchInput(t_s, max(0.0, speed), bool(car_state.standstill), bool(car_state.gasPressed),
                          bool(car_state.brakePressed), gas_fraction(car_state.gas, brand))
  except (AttributeError, TypeError, ValueError):
    return None


# --- a run -------------------------------------------------------------------------------------------------------------
OFF, READY, RUN, DONE, STOPPED = "off", "ready", "run", "done", "stopped"
READY_HOLD_S = 0.28       # both pedals about 0.3 s: a foot going from one to the other may touch both
READY_KEEP_S = 1.5        # and the screen waits this long for a foot that let go
# Of the 90 times the Traverse pulled away in its logs since it has a comma pedal, half took 0.14 of it or less and the
# hardest everyday one 0.40. The full-throttle one passed 0.5 1.3 s after its first touch.
HARD_GAS = 0.5
HARD_WITHIN_S = 3.0
ROLL_S, ROLL_MPS = 1.0, 3.0 * KPH   # the car may creep this much between the brake and the accelerator
LIFT_S = 0.7              # off the accelerator this long ends a run
MAX_RUN_S = 40.0
NO_MOVE_S = 5.0           # down, and the car does not go (the parking brake)
RESULT_S = 10.0
RESULT_STANDING_S = 60.0  # a car that stops meanwhile keeps the result up this long
STOPPED_S = 2.5
STALE_S = 0.6             # without the car's data
EDGE_S = 0.1              # how long a pedal was held counts at most this much of the gap it changed in
OFF_SHOWN_S = 0.06        # a start less certain than this is shown with the result
ACCEL_WINDOW_S = 0.5      # the acceleration is the speed gained over this long


@dataclass(frozen=True)
class Goals:
  first: float              # m/s
  final: float
  first_text: str
  final_text: str
  unit: str


METRIC = Goals(60.0 * KPH, 100.0 * KPH, "60", "100", "km/h")
IMPERIAL = Goals(30.0 * MPH, 60.0 * MPH, "30", "60", "mph")


@dataclass(frozen=True)
class Record:
  first_s: float | None = None
  final_s: float | None = None
  peak_g: float | None = None
  distance_m: float = 0.0
  off_s: float = 0.0              # how far off the start may be

  @property
  def between_s(self) -> float | None:
    """Between the two as they are shown, so the three times add up on the screen."""
    return None if self.final_s is None or self.first_s is None else shown_seconds(self.final_s) - shown_seconds(self.first_s)


class LaunchTimer:
  """Follows the pedals and the speed, one carState at a time."""

  def __init__(self) -> None:
    self.phase = OFF
    self.record = Record()          # of the run now shown
    self.last: Record | None = None   # the latest run with a result
    self.stopped_s = 0.0            # a run without one: how long it went
    self._prev: HudLaunchInput | None = None
    self._seen = -1e9               # when a new reading last came, on this screen's clock
    self._stood = -1e9
    self._both: float | None = None
    self._ready = -1e9
    self._start: float | None = None      # of a run, shown or not yet
    self._start_here = 0.0                # the same moment on this screen's clock
    self._lifted: float | None = None
    self._hidden = Record()               # of a start that may still turn into a run
    self._first = Record()                # the run as it was at the first goal
    self._speeds: deque[tuple[float, float]] = deque()
    self._ended = self._until = 0.0
    self._stopped = False                 # the car stopped while its result was up
    self._goals = METRIC

  def elapsed(self, now: float) -> float:
    return max(0.0, now - self._start_here) if self.phase == RUN else 0.0

  def _clear(self) -> None:
    self.phase = OFF
    self._both = self._start = self._prev = None

  def update(self, reading: HudLaunchInput | None, gear: str, now: float, goals: Goals = METRIC) -> None:
    if goals is not self._goals:    # the units were changed: what was timed is not to these goals
      self._goals, self.last = goals, None
      self._clear()
    if gear in ("P", "R", "N"):
      self._clear()
      return
    prev = self._prev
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
      self._prev = reading
    if self.phase in (DONE, STOPPED):
      at = self._prev
      if self.phase == DONE and at is not None and at.standing:
        self._stopped = True
        self._until = max(self._until, min(now + 1.0, self._ended + RESULT_STANDING_S))
      if now >= self._until or (self._stopped and at is not None and at.speed_mps > ROLL_MPS):
        self.phase = OFF

  def _step(self, prev: HudLaunchInput, at: HudLaunchInput, gear: str, now: float) -> None:
    moment = (prev.t_s + at.t_s) * 0.5          # of a pedal that changed between the two
    since, until = max(moment, at.t_s - EDGE_S), min(moment, prev.t_s + EDGE_S)   # for how long it was held
    both = at.gas_on and at.brake_on and at.standing and gear == "D"
    if both and self._both is None:
      self._both = since
    if self._both is not None and (at.t_s if both else until) - self._both >= READY_HOLD_S:
      self.phase, self._start, self._ready = READY, None, at.t_s
    if not both:
      self._both = None

    if self.phase == RUN:
      if not at.gas_on and self._lifted is None:
        self._lifted = since
      if self._lifted is not None and (until if at.gas_on else at.t_s) - self._lifted > LIFT_S + 1e-6:
        self.record = self._measure(prev, at, self.record)   # it may still have rolled past a goal
        self._end(at, now)
      elif at.gas_on:
        self._lifted = None

    go = at.gas_on and not at.brake_on
    if (go and not (prev.gas_on and not prev.brake_on) and self.phase != RUN and gear == "D" and
        (prev.standing or (at.t_s - self._stood <= ROLL_S and at.speed_mps <= ROLL_MPS))):
      self._start, self._start_here = moment, now - (at.t_s - moment)
      self._lifted = None
      self._speeds.clear()
      self._speeds.append((prev.t_s, prev.speed_mps))
      run = Record(off_s=at.t_s - moment)
      if self.phase == READY:
        self.phase = RUN
    elif self._start is None:
      if self.phase == READY and at.t_s - self._ready > READY_KEEP_S:
        self.phase = OFF
      return
    else:
      run = self.record if self.phase == RUN else self._hidden
    run = self._measure(prev, at, run)
    ran = at.t_s - self._start
    if self.phase != RUN:
      if not go or ran > HARD_WITHIN_S:   # an everyday start
        self._start = None
        return
      self._hidden = run
      if at.gas is None or at.gas <= HARD_GAS:
        return
      self.phase = RUN
    self.record = run
    if run.final_s is not None or at.brake_on or ran > MAX_RUN_S or (ran > NO_MOVE_S and at.speed_mps < 1.0 * KPH):
      self._end(at, now)

  def _measure(self, prev: HudLaunchInput, at: HudLaunchInput, run: Record) -> Record:
    """The run after the next reading, or where it passes the last goal on the way to it."""
    for goal in (self._goals.first, self._goals.final):
      if prev.speed_mps < goal <= at.speed_mps:
        share = (goal - prev.speed_mps) / (at.speed_mps - prev.speed_mps)
        passing = replace(at, t_s=prev.t_s + (at.t_s - prev.t_s) * share, speed_mps=goal)
        run, prev = self._advance(prev, passing, run), passing
        if goal == self._goals.final:
          return replace(run, final_s=passing.t_s - self._start)
        if run.first_s is None:
          run = self._first = replace(run, first_s=passing.t_s - self._start)
    return self._advance(prev, at, run)

  def _advance(self, prev: HudLaunchInput, at: HudLaunchInput, run: Record) -> Record:
    distance = (prev.speed_mps + at.speed_mps) * 0.5 * (at.t_s - max(prev.t_s, self._start))
    speeds, peak, back = self._speeds, run.peak_g, at.t_s - ACCEL_WINDOW_S
    speeds.append((at.t_s, at.speed_mps))
    while len(speeds) > 2 and speeds[1][0] <= back:
      speeds.popleft()
    (t0, v0), (t1, v1) = speeds[0], speeds[1]
    if t0 <= back:
      then = v0 + (v1 - v0) * (back - t0) / (t1 - t0)
      peak = max(peak or 0.0, (at.speed_mps - then) / ACCEL_WINDOW_S / G)
    return replace(run, distance_m=run.distance_m + distance, peak_g=peak)

  def _end(self, at: HudLaunchInput, now: float) -> None:
    self._ended, self._stopped = now, False
    if self.record.first_s is None:
      self.phase, self.stopped_s, self._until = STOPPED, at.t_s - self._start, now + STOPPED_S
    else:
      if self.record.final_s is None:   # the result is the first goal's, with everything as it was there
        self.record = self._first
      self.phase, self.last, self._until = DONE, self.record, now + RESULT_S
    self._start = None


# --- the screen --------------------------------------------------------------------------------------------------------
SPORT_S = 0.3
GAS_FOLLOW_S, RPM_FOLLOW_S = 0.05, 0.08
CRITICAL = 2                # selfdriveState.alertStatus

# the ring in the middle: the engine's speed, or without it the car's on the way to the goal; open at the bottom
RING_CX, RING_CY, RING_R, RING_W = L3.DESIGN_W * 0.5, 262.0, 234.0, 15.0
RING_FROM, RING_SWEEP, RING_STEPS = 135.0, 270.0, 60
RING_TRACK: Color = (255, 255, 255, 30)
TICK_IN, TICK_LEN, TICK_W = 8.0, 9.0, 2.5
TICK_LABEL_IN, TICK_LABEL = 34.0, 20.0
TICK: Color = (255, 255, 255, 120)
RPM_MAX, RPM_MAX_DIESEL = 7000, 5000
GLOW_RX, GLOW_RY = 480.0, 330.0
GLOW = {READY: (255, 128, 0), RUN: (255, 59, 48), DONE: (52, 199, 89), STOPPED: (120, 130, 150)}
GLOW_ALPHA = 80
READY_PULSE_S = 1.6

LABEL_CY, LABEL_SIZE = 176.0, 27.0
TIME_CY, TIME_SIZE = 256.0, 116.0
NOTE_CY, NOTE_SIZE = 338.0, 28.0
NOTE_COLORS = {READY: (255, 170, 90), RUN: (255, 120, 112), DONE: (110, 222, 140), STOPPED: (190, 196, 208)}
UNIT_CY, UNIT_SIZE = 424.0, 20.0

# left, under the speed: the pedals
PEDAL_X, PEDAL_ICON = 106.0, 36.0
PEDAL_BAR_X, PEDAL_BAR_W, PEDAL_BAR_H = 164.0, 270.0, 10.0
GAS_CY, BRAKE_CY = 312.0, 372.0

# right, under the status row: the run's other figures
ROW_X, ROW_RIGHT = 1440.0, L3.CLOCK_RIGHT
ROW_CY, ROW_STEP = 142.0, 70.0
ROW_LABEL, ROW_VALUE, ROW_UNIT, ROW_UNIT_GAP, ROW_UNIT_W = 26.0, 44.0, 25.0, 7.0, 34.0
LINE_X, LINE_TOP, LINE_BOTTOM = 1400.0, 112.0, 436.0
BASIS_CY, BASIS_SIZE = 422.0, 22.0
DIM = 0.5

SECONDS, NONE = "초", "—"
NOTES = {READY: "브레이크를 떼면 시작", RUN: "측정 중", DONE: "기록", STOPPED: "여기까지"}
PEAK, DISTANCE, LAST, BASIS = "최고 가속", "달린 거리", "지난 기록", "실제 속도 기준"
ARROW, RPM_UNIT = " → ", "× 1000 rpm"
CODEPOINTS = frozenset(map(ord, "".join((SECONDS, NONE, *NOTES.values(), PEAK, DISTANCE, LAST, BASIS, ARROW, RPM_UNIT, "·±"))))


@dataclass(frozen=True)
class Row:
  label: str
  value: str
  unit: str


@dataclass(frozen=True)
class Gauge:
  fraction: float
  labels: tuple[str, ...]          # evenly spaced over the ring
  unit: str
  warm: float = 2.0                # from here on orange, and red from hot (over 1: never)
  hot: float = 2.0


@dataclass(frozen=True)
class SportView:
  progress: float = 0.0            # 0 the driving layout, 1 this screen
  phase: str = OFF
  label: str = ""
  time: str = ""
  note: str = ""
  rows: tuple[Row, ...] = ()
  dim: bool = False                # the rows are the last run's, or empty
  basis: str = ""
  gauge: Gauge | None = None
  gas: float = 0.0
  brake: bool = False
  glow: float = 1.0

  @property
  def driving(self) -> float:
    return RV.driving_share(self.progress)

  @property
  def alpha(self) -> float:
    return RV.screen_share(self.progress)


def shown_seconds(seconds: float) -> float:
  """Cut to hundredths, not rounded: a running clock never shows one it has not reached."""
  return math.floor(max(0.0, seconds) * 100.0 + 1e-6) / 100.0


def seconds_text(seconds: float) -> str:
  return f"{shown_seconds(seconds):.2f}"


def rows(record: Record | None, goals: Goals) -> tuple[Row, ...]:
  record = record or Record()

  def seconds(value: float | None) -> tuple[str, str]:
    return (NONE, "") if value is None else (seconds_text(value), SECONDS)

  peak = (NONE, "") if record.peak_g is None else (f"{record.peak_g:.2f}", "g")
  metres = record.distance_m if goals is METRIC else record.distance_m / 0.3048
  distance = (NONE, "") if record.distance_m <= 0.0 else (f"{metres:.0f}", "m" if goals is METRIC else "ft")
  return (Row(f"0{ARROW}{goals.first_text}", *seconds(record.first_s)),
          Row(f"{goals.first_text}{ARROW}{goals.final_text}", *seconds(record.between_s)),
          Row(PEAK, *peak), Row(DISTANCE, *distance))


def gauge(rpm: float | None, diesel: bool, speed_mps: float, goals: Goals) -> Gauge:
  if rpm is None:
    return Gauge(max(0.0, min(1.0, speed_mps / goals.final)), tuple(str(int(goals.final_text) * i // 5) for i in range(6)),
                 goals.unit)
  top = RPM_MAX_DIESEL if diesel else RPM_MAX
  limits = L3.SHIFT_RPMS_DIESEL if diesel else L3.SHIFT_RPMS
  return Gauge(max(0.0, min(1.0, rpm / top)), tuple(str(i) for i in range(top // 1000 + 1)), RPM_UNIT,
               limits[0] / top, limits[-1] / top)


def ring_color(at: float, g: Gauge) -> Color:
  if at <= g.warm:
    return L3.WHITE
  share = min(1.0, (at - g.warm) / (g.hot - g.warm))
  return tuple(round(a + (b - a) * share) for a, b in zip(L3.SHIFT_ORANGE, L3.SHIFT_RED, strict=True))


def ring_point(at: float, radius: float) -> tuple[float, float]:
  angle = math.radians(RING_FROM + RING_SWEEP * at)
  return RING_CX + radius * math.cos(angle), RING_CY + radius * math.sin(angle)


@lru_cache(maxsize=512)
def _ring_edge(at: float) -> tuple[tuple[float, float], ...]:
  """The ring's four contours at one place, inside out: its two edges, each ramped over L3.AA_PX."""
  half = L3.AA_PX * 0.5
  return tuple(ring_point(at, r) for r in (RING_R - RING_W - half, RING_R - RING_W + half, RING_R - half, RING_R + half))


def ring_strips(start: float, end: float, color_at, alpha: float):
  """The ring from start to end (0..1), coloured along the way, as strips for _l2_strip."""
  places = [start, *(i / RING_STEPS for i in range(RING_STEPS + 1) if start < i / RING_STEPS < end), round(end, 3)]
  edges = [_ring_edge(at) for at in places]
  solid = [L3.with_alpha(color_at(at), alpha) for at in places]
  clear = [L3.with_alpha(color, 0.0) for color in solid]
  for i, (inner, outer) in enumerate(((clear, solid), (solid, solid), (solid, clear))):
    yield [e[i] for e in edges], [e[i + 1] for e in edges], inner, outer


class SportAnimator:
  def __init__(self) -> None:
    self.timer = LaunchTimer()
    self._last: float | None = None
    self._progress = 0.0
    self._view = SportView()
    self._gas = 0.0
    self._rpm: float | None = None        # None on a car that never told it

  def update(self, state: ClusterUiState, now: float, is_metric: bool = True) -> SportView:
    dt = 0.0 if self._last is None else min(L3.MAX_DT_S, max(0.0, now - self._last))
    self._last = now
    timer, goals = self.timer, METRIC if is_metric else IMPERIAL
    timer.update(state.launch, RV.gear_slot(state), now, goals)
    shown = timer.phase != OFF and (state.alert is None or state.alert.status < CRITICAL)
    self._progress = L2.approach(self._progress, 1.0 if shown else 0.0, dt, SPORT_S)
    info = state.vehicle_info
    rpm = getattr(info, "engine_rpm", None)
    if self._progress <= 0.0:
      self._gas = 0.0
      if rpm is not None:
        self._rpm = rpm
      self._view = SportView()
      return self._view
    if timer.phase == OFF:          # going: what it last said, fading
      self._view = replace(self._view, progress=self._progress)
      return self._view
    reading = state.launch
    if reading is not None:
      self._gas = RV.follow(self._gas, reading.gas if reading.gas is not None else float(reading.gas_on), dt,
                            GAS_FOLLOW_S, 0.003)
    if self._rpm is not None or rpm is not None:   # none any more: the engine stands (auto stop)
      self._rpm = rpm if self._rpm is None else RV.follow(self._rpm, rpm or 0.0, dt, RPM_FOLLOW_S, 5.0)
    self._view = self._content(timer, now, goals, reading, bool(getattr(info, "diesel", False)))
    return self._view

  def _content(self, timer: LaunchTimer, now: float, goals: Goals, reading: HudLaunchInput | None, diesel: bool) -> SportView:
    phase, record, reached = timer.phase, timer.record, goals.final_text
    seconds, note, basis, glow = 0.0, NOTES[phase], BASIS, 1.0
    if phase == READY:
      record = timer.last
      if record is not None:
        shown = record.final_s if record.final_s is not None else record.first_s
        basis = f"{LAST} {seconds_text(shown)}{SECONDS} · {BASIS}"
      glow = 0.8 + 0.2 * math.cos(now / READY_PULSE_S * 2.0 * math.pi)
    elif phase == RUN:
      seconds = timer.elapsed(now)
    elif phase == STOPPED:
      seconds = timer.stopped_s
    else:
      if record.final_s is not None:
        seconds = record.final_s
      else:
        seconds, reached = record.first_s, goals.first_text
      if record.off_s > OFF_SHOWN_S:
        note += f" ±{math.ceil(record.off_s * 10.0 - 1e-6) / 10.0:.1f}{SECONDS}"   # never less than it may be
    speed = 0.0 if reading is None else reading.speed_mps
    return SportView(self._progress, phase, f"0{ARROW}{reached} {goals.unit}", seconds_text(seconds), note,
                     rows(record, goals), phase == READY, basis, gauge(self._rpm, diesel, speed, goals), self._gas,
                     reading is not None and reading.brake_on, glow)
