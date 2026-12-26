"""Low-speed lane alert (user request 2026-12-16): below the car's minimum steering speed openpilot does not steer, so a
car left to itself drifts out of its lane. selfdrived raises lowSpeedLaneDeparture (a "take the wheel" warning with
sound) while all of these hold:

- openpilot would steer (engaged or Always Lateral, steering allowed) but does not because the car is slow: carControl
  latActive off, or on for less than LAT_RAMP_S (the Traverse EPS torque builds over about 0.5 s after it turns on,
  measured 2026-12-16 over 50 starts, so steering is not really there until about 12 km/h on the cluster when pulling
  away), at a speed from MIN_SPEED up to the car's minimum steering speed plus SPEED_MARGIN;
- in drive and moving, no turn signal for BLINKER_HOLD_S, no lane change under way;
- the driver is not holding the wheel: no steeringPressed for HANDS_OFF_S;
- a lane line the model sees (probability > LINE_PROB) is within NEAR_M of the car's centre on its side (the camera
  offset of the stock LDW, controls/lib/ldw.py), for NEAR_S. The stock LDW's 1.08 m never fired at low speed over 40
  Traverse drives (12/11-12/16; the closest came 3 cm short); 1.15 m (the body of the 2.0 m wide Traverse about 15 cm
  from the line's centre, 8 cm from its inner edge) fired 4 times there, at 6-11 km/h, each 0.8-1.6 s;
- the car is heading over that line (user request 2026-12-26): as it is steered now, its body reaches the line's inner edge
  (TOUCH_M) somewhere on the way it still travels without steering, AHEAD_S or less if it stops or openpilot steers before
  that, at HEADING or more to the line and CLOSING_M closer than when this began. Up to SURE_HEADING this has to hold for
  UNSURE_S longer than it did not: the model's lines waver by as much for a moment. A car that keeps its place beside a line while it stops or
  pulls away is not drifting: the one warning in the 12/23-12/26 logs was that (left of the lane's centre, braking from 13
  to 3 km/h, the line no closer at the end), and it is gone with this. Lines the model is unsure of (LINE_STD) do not count
  either: at a stop they moved by 40 cm.

It stays on while that holds, and at least MIN_ON_S unless the driver steers, the car stands or openpilot steers again (or
would no longer steer at all); after that it ends once the line moves away, the speed leaves the band and so on.
A new one on a side needs that side's line seen REARM_M further away (or not seen for REARM_LOST_S while the model is
current: a one-frame dropout does not count) and COOLDOWN_S since the last one ended, so a car that keeps close to a
line (a narrow street) is warned once, not over and over. Only a modelV2 sample at most MODEL_MAX_AGE_S old counts, and
nothing from before the first frame is assumed: the wheel and blinker holds count from it. Alert only: nothing here steers or
brakes.
"""
import math
from collections.abc import Callable

import numpy as np

from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.controls.lib.latcontrol import MIN_LATERAL_CONTROL_SPEED

LAT_RAMP_S = 1.0
MIN_SPEED = 3 / 3.6         # m/s: slower than a walk, a line this close is a parking manoeuvre
SPEED_MARGIN = 1.0          # m/s (3.6 km/h) above the minimum steering speed, for the torque ramp above
BLINKER_HOLD_S = 5.0
HANDS_OFF_S = 1.0
LINE_PROB = 0.5
NEAR_M = 1.15
NEAR_S = 0.3
REARM_M = 0.2
COOLDOWN_S = 5.0
MIN_ON_S = 1.5
REARM_LOST_S = 3.0          # a line not seen this long (while the model is current) also re-arms its side
MODEL_MAX_AGE_S = 0.15      # modelV2 comes at 20 Hz: an older sample is not taken as the line now
AHEAD_S = 3.0
STEPS = 8                   # the way ahead is looked at in this many places: turning back later does not undo a touch
PULLING_AWAY = 0.1          # m/s^2: gaining more than this the car gets to the minimum steering speed
TOUCH_M = 0.075             # past the near threshold: 1.075 m from the centre is the inner edge of a 15 cm line
HEADING = 0.0052            # 0.3 degrees: less is what the model's lines waver by
SURE_HEADING = 0.0096       # 0.55 degrees: up to here they do so for a moment, and it has to hold for UNSURE_S, not NEAR_S
UNSURE_S = 0.8
FRAME_S = 0.05              # the longest one frame counts for that
CLOSING_M = 0.013           # HEADING for AHEAD_S at MIN_SPEED: more asked of the last metre before a stop, no less seen at a crawl
LINE_STD = 0.3


def line_gaps(lane_lines, lane_line_probs) -> tuple[float | None, float | None]:
  """(left, right) distance past the near threshold for the two lines next to the car, in metres; > 0 is outside the
  threshold (farther), <= 0 is near. None for a line the model does not see."""
  if len(lane_lines) < 3 or len(lane_line_probs) < 3:
    return None, None
  left = right = None
  if lane_line_probs[1] > LINE_PROB and len(lane_lines[1].y):
    left = -float(lane_lines[1].y[0]) - (NEAR_M + CAMERA_OFFSET)
  if lane_line_probs[2] > LINE_PROB and len(lane_lines[2].y):
    right = float(lane_lines[2].y[0]) - (NEAR_M - CAMERA_OFFSET)
  return left, right


def wheel_curvature(CP, CS, sm) -> float:
  """Of the car's path with the wheel as it is, in 1/m, left positive. Slow, so no slip."""
  if CP.steerRatio <= 0 or CP.wheelbase <= 0:
    return 0.0
  offset = sm['liveParameters'].angleOffsetDeg if sm.valid['liveParameters'] else 0.0
  return math.radians(CS.steeringAngleDeg - offset) / (CP.steerRatio * CP.wheelbase)


def gaps_ahead(lane_lines, lane_line_stds, distances: np.ndarray, curvature: float) -> tuple[np.ndarray | None, np.ndarray | None]:
  """line_gaps() as they will be `distances` metres on, the wheel held as it is (curvature in 1/m, left positive).
  None for a line whose place the model is not sure of or does not give."""
  if len(lane_lines) < 3 or len(lane_line_stds) < 3:
    return None, None
  out: list[np.ndarray | None] = []
  for i, side, near in ((1, -1.0, NEAR_M + CAMERA_OFFSET), (2, 1.0, NEAR_M - CAMERA_OFFSET)):
    line = lane_lines[i]
    if not lane_line_stds[i] <= LINE_STD or len(line.y) < 2 or len(line.x) != len(line.y):
      out.append(None)
    else:
      out.append(side * (np.interp(distances, line.x, line.y) + curvature * distances ** 2 / 2) - near)
  return out[0], out[1]


class LowSpeedLaneAlert:
  def __init__(self):
    self.on = False
    self.on_at = float('-inf')
    self.armed = [True, True]          # per side (left, right): a side that warned waits until the car moved away
    self.seen_at = [float('-inf')] * 2
    self.near_since: float | None = None
    self.looked = 0.0                  # s that the car was heading over a line, less those since that it was not, UNSURE_S at the most
    self.looked_at: float | None = None
    self.near_from: list[float | None] = [None, None]   # the widest gaps since that began: the model may put a line too near at first
    self.ended_at = float('-inf')
    self.lat_on_at: float | None = None
    self.blinker_at: float | None = None
    self.pressed_at: float | None = None

  def reach(self, now: float, v_ego: float, a_ego: float, min_steer_speed: float) -> float:
    """How far the car goes before it stops or openpilot steers it, AHEAD_S at the most, in metres."""
    seconds = min(AHEAD_S, v_ego / -a_ego) if a_ego < 0 else AHEAD_S
    if self.lat_on_at is not None:
      steers_in = LAT_RAMP_S - (now - self.lat_on_at)
      if v_ego + a_ego * steers_in > min_steer_speed:   # or it is too slow again by then
        seconds = min(seconds, steers_in)
    elif a_ego > PULLING_AWAY:
      seconds = min(seconds, max(min_steer_speed - v_ego, 0.0) / a_ego + LAT_RAMP_S)
    return v_ego * seconds + a_ego * seconds ** 2 / 2

  def heading_over(self, side: int, gap: float, distances: np.ndarray, later: np.ndarray | None) -> float:
    """The angle at which the body reaches that side's line on the way ahead, 0 if it does not (gap: now, later:
    gaps_ahead() at the distances)."""
    if later is None:
      return 0.0
    angles = (gap - later) / distances
    over = (later <= -TOUCH_M) & (angles >= HEADING) & (self.near_from[side] - later >= CLOSING_M)
    return float(angles[over].max()) if over.any() else 0.0

  def update(self, now: float, *, lat_expected: bool, lat_active: bool, v_ego: float, min_steer_speed: float,
             standstill: bool, drive: bool, blinker: bool, lane_change: bool, steering_pressed: bool,
             model_ok: bool, model_age: float, gaps: tuple[float | None, float | None], a_ego: float,
             ahead: Callable[[np.ndarray], tuple[np.ndarray | None, np.ndarray | None]]) -> bool:
    """One selfdrived frame; True while the alert should be raised. model_age: seconds since the modelV2 sample.
    ahead: gaps_ahead() of the same sample for some distances, asked only when everything else holds."""
    passed = min(now - self.looked_at, FRAME_S) if self.looked_at is not None else 0.0
    self.looked_at = now
    if self.pressed_at is None:   # nothing known from before the first frame: count from here (Codex review B-4)
      self.pressed_at = self.blinker_at = now
    if lat_active:
      self.lat_on_at = now if self.lat_on_at is None else self.lat_on_at
    else:
      self.lat_on_at = None
    if blinker:
      self.blinker_at = now
    if steering_pressed:
      self.pressed_at = now

    # only a current model sample counts (Codex review B-2: one near sample must not fill NEAR_S while modelV2 stalls)
    current = model_ok and 0.0 <= model_age <= MODEL_MAX_AGE_S
    sides = gaps if current else (None, None)
    for i, gap in enumerate(sides):
      if not current:
        continue
      if gap is not None:
        self.seen_at[i] = now
        if gap > REARM_M:
          self.armed[i] = True   # this side's line seen well away: the next approach may warn again
      elif now - self.seen_at[i] >= REARM_LOST_S:
        self.armed[i] = True     # gone for a while (not a one-frame dropout, Codex review B-1)

    steering_off = not lat_active or (self.lat_on_at is not None and now - self.lat_on_at < LAT_RAMP_S)
    limit = max(min_steer_speed, MIN_LATERAL_CONTROL_SPEED) + SPEED_MARGIN
    slow = MIN_SPEED < v_ego < limit and not standstill
    hands_off = now - self.pressed_at >= HANDS_OFF_S
    quiet = now - self.blinker_at >= BLINKER_HOLD_S and not lane_change
    near_sides = [i for i, gap in enumerate(sides) if gap is not None and gap <= 0.0]
    driving = lat_expected and steering_off and slow and drive and hands_off and quiet
    holds = driving and bool(near_sides)
    self.near_from = [gap if self.looked <= 0 or began is None else began if gap is None else max(began, gap)
                      for began, gap in zip(self.near_from, sides, strict=True)]
    heading = 0.0
    if holds:
      distances = self.reach(now, v_ego, a_ego, min_steer_speed) * np.arange(1, STEPS + 1) / STEPS
      later = ahead(distances)
      over = {i: self.heading_over(i, sides[i], distances, later[i]) for i in near_sides}
      near_sides, heading = [i for i in near_sides if over[i]], max(over.values())
      holds = bool(near_sides)

    if self.on:
      if holds or (now - self.on_at < MIN_ON_S and lat_expected and steering_off and not steering_pressed and not standstill):
        return True
      self.on = False
      self.ended_at = now
      self.near_since, self.looked = None, 0.0
      return False

    if not holds:
      self.near_since, self.looked = None, max(0.0, self.looked - passed) if driving else 0.0
      return False
    if self.near_since is None:
      self.near_since = now
    else:
      self.looked = min(self.looked + passed, UNSURE_S)
    if (any(self.armed[i] for i in near_sides) and now - self.ended_at >= COOLDOWN_S and
        (self.looked >= UNSURE_S or heading > SURE_HEADING and now - self.near_since >= NEAR_S)):
      self.on, self.on_at = True, now
      for i in near_sides:
        self.armed[i] = False
      return True
    return False
