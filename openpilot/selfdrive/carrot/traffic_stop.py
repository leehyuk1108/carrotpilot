from __future__ import annotations

from collections import deque
from statistics import median

import numpy as np

from opendbc.car.gm.values import is_engine_car_long
from openpilot.selfdrive.controls.radar_constants import RADAR_TO_CAMERA


TRAFFIC_STOP_ENTRY_STEERING_LIMIT_DEG = 50.0
MODEL_LEAD_STOP_OFFSET_M = 2.0
MODEL_LEAD_STOP_CONFIRM_FRAMES = 5
MODEL_LEAD_STOP_PROBABILITY_MIN = 0.90
MODEL_LEAD_STOP_DISTANCE_MIN_M = 4.0
MODEL_LEAD_STOP_DISTANCE_MAX_M = 80.0
MODEL_LEAD_STOP_GAP_MIN_M = 0.0
MODEL_LEAD_STOP_GAP_MAX_M = 3.0
MODEL_LEAD_STOP_SPEED_MAX_MPS = 2.0
MODEL_LEAD_STOP_X_STD_MAX_M = 5.0
MODEL_LEAD_STOP_Y_STD_MAX_M = 0.75
MODEL_LEAD_STOP_V_STD_MAX_MPS = 1.5


class TrafficStopModelLeadMatcher:
  """Recognize when an E2E stop point belongs to a stationary model lead.

  The driving model normally places its ego stop endpoint about 2 m behind a
  queued vehicle.  Once that relationship is stable, expose the vehicle's
  approximate position as the MPC obstacle while keeping the normal configured
  following distance.  This is deliberately only an E2E obstacle correction;
  it never publishes or promotes a radar lead.
  """

  def __init__(self, confirm_frames: int = MODEL_LEAD_STOP_CONFIRM_FRAMES):
    self._confirm_frames = max(1, int(confirm_frames))
    self._lead_distances = deque(maxlen=self._confirm_frames)
    self._lead_velocities = deque(maxlen=self._confirm_frames)
    self._match_count = 0
    self._confirmed = False

  def _clear_pending(self) -> None:
    self._lead_distances.clear()
    self._lead_velocities.clear()
    self._match_count = 0

  def reset(self) -> None:
    self._clear_pending()
    self._confirmed = False

  def update(self, *, stop_active: bool, allow_confirmation: bool, active_lead: bool,
             stop_distance: float, lead_probability: float, lead_distance: float,
             lead_velocity: float, lead_x_std: float, lead_y_std: float,
             lead_v_std: float) -> float:
    if not stop_active or active_lead:
      self.reset()
      return 0.0

    if self._confirmed:
      return MODEL_LEAD_STOP_OFFSET_M

    values = (
      stop_distance, lead_probability, lead_distance, lead_velocity,
      lead_x_std, lead_y_std, lead_v_std,
    )
    if not allow_confirmation or not all(np.isfinite(value) for value in values):
      self._clear_pending()
      return 0.0

    self._lead_distances.append(float(lead_distance))
    self._lead_velocities.append(float(lead_velocity))
    filtered_distance = float(median(self._lead_distances))
    filtered_velocity = float(median(self._lead_velocities))
    endpoint_gap = filtered_distance - float(stop_distance)

    valid = (
      float(lead_probability) >= MODEL_LEAD_STOP_PROBABILITY_MIN
      and MODEL_LEAD_STOP_DISTANCE_MIN_M <= filtered_distance <= MODEL_LEAD_STOP_DISTANCE_MAX_M
      and MODEL_LEAD_STOP_GAP_MIN_M <= endpoint_gap <= MODEL_LEAD_STOP_GAP_MAX_M
      and abs(filtered_velocity) <= MODEL_LEAD_STOP_SPEED_MAX_MPS
      and 0.0 <= float(lead_x_std) <= MODEL_LEAD_STOP_X_STD_MAX_M
      and 0.0 <= float(lead_y_std) <= MODEL_LEAD_STOP_Y_STD_MAX_M
      and 0.0 <= float(lead_v_std) <= MODEL_LEAD_STOP_V_STD_MAX_MPS
    )
    self._match_count = self._match_count + 1 if valid else 0
    if not valid:
      self._lead_distances.clear()
      self._lead_velocities.clear()
    elif self._match_count >= self._confirm_frames:
      self._confirmed = True

    return MODEL_LEAD_STOP_OFFSET_M if self._confirmed else 0.0


class StandingLeadStop:
  """Hand a signal stop over to the car standing just past its stop point (user request 2026-12-25).

  A red without a lead makes the stop point the model's end. A car seen standing there afterwards took over only within 2 m
  of that point, but the model ends 3-6 m behind a standing car, measured with its own lead: 0000034e 14:23:52, at the red
  the lead was lost at 50 m and came back at 46 m, the end stayed 7-9 m short of it, and as the plan brakes harder than the
  model expects it fell further back: the car stopped 14.1 m behind (12.0 m on 2026-12-24 01:31).

  Up to MAX_GAP the stop is that car's: following it stops at most a few metres past the model's own point. A car further
  past it may stand beyond the stop line or the crossing, and the signal stop stays; the car the plan would follow
  (radarState) must be as near as the model's. Only while approaching: once stopped at a red, a car that comes to stand in
  front is no reason to go on.

  The red still counts until the car has stopped: when the lead drives off, or another one further away takes its place, the
  signal stop comes back at the next red. When the lead is lost it comes back at once, as if it had never been handed over: a
  red is not seen again from e2eCruise while the car brakes. Either way it stays for that stop (Codex reviews 2026-12-25 R3,
  N3, N4, P9, Q3). The 2 m rule still applies to it, and that lead is followed under the same watch (S3), which a green ends.
  A lead lost under STOP_MADE_SPEED, where the car hardly brakes any more, brings the stop back only at a red (V2); it
  waits for that red also when the car comes to stand (W2).

  Meanwhile the stop point is measured on as e2eStop does with its own: a stop that comes back is where it would be without
  the handover (Z1, Z2). Only frames without the red differ, which reset it there and leave their ends in the planner's
  filter: here it is counted down through them, and so is the filter (X1), unless what those frames saw is nearer (AA2). Once
  the stop was as good as made it does not move away again (W1). A lead the 2 m rule took would have ended that stop in any
  case: the one that comes back after it is no further than one that begins there (AA1). All that is over where the lead stood
  at the first handover: a red seen from there on is another one (X2, Y1)."""
  PROBABILITY_MIN = 0.9
  SPEED_MAX = 1.0  # m/s
  MAX_GAP = 9.0  # m from the model's end to the lead, both from the camera
  DISTANCE_MAX = 50.0  # m, further away the model's end still moves by more than the gap
  CONFIRM_FRAMES = 5
  STOP_MADE_SPEED = 0.3  # m/s, as carrot_functions.py takes a signal stop as made
  STOOD_SPEED = 0.1  # m/s: stopped behind that car, an ordinary stop from here
  LEFT_SPEED = 2.5  # m/s: the lead drives off, more than a queue closing up
  LEFT_DISTANCE = 5.0  # m past where it was at the last handover
  LEAD_AT_END = 2.0  # m past the model's end, the rule of carrot_functions.py
  STOP_POINT_KEPT = 10.0  # m: nearer than this e2eStop counts the distance down instead of taking the model's end
  END_FRAMES = 15  # the planner filters the model's end by the median of three and the mean of these (update_stop_dist)

  def __init__(self):
    self._count = 0
    self.came_back = False  # this signal stop was handed over once and is not again
    self._watching = False  # the lead is followed in place of the signal stop
    self._lead_place = None  # m to where the lead stood at the first handover; None: nothing of a handed over stop is kept
    self._followed_place = 0.0  # m to where the lead was at the last one
    self._stop_place = 0.0  # m to the stop point of that stop, before the handover the planner's
    self._made = False  # it was as good as made once
    self._begins_anew = False  # without the handover the 2 m rule would have ended it since
    self._left_count = 0
    self._waits_for_red = False
    self._red = False  # the last frame had it
    self._driven = 0.0  # m in the last frame, which the planner takes off after this has run
    self._model_ends = deque(maxlen=self.END_FRAMES + 2)  # m, the last ones
    self._ends = deque(maxlen=self.END_FRAMES + 2)  # m, of a stop that was handed over the ones with the red

  def update(self, stopping: bool, lead_detected: bool, v_ego: float, model, radar_lead, made: bool = False, stop_place: float = 0.0) -> bool:
    """stopping: a signal stop is under way (e2eStop). True hands it over to radar_lead. made: it is as good as made
    (e2eStopped, under 0.3 m/s). stop_place: m to the stop point, 0 also in every frame without the red."""
    if self._lead_place is None and stop_place > 0.0:
      self._stop_place, self._driven = float(stop_place), 0.0
    if not stopping and not made:
      self.came_back = False
      if not self._watching:
        self._lead_place = None
    ready = stopping and lead_detected and not self.came_back and v_ego >= self.STOP_MADE_SPEED and \
      self._standing_at_stop(model, radar_lead)
    self._count = self._count + 1 if ready else 0
    return self._count >= self.CONFIRM_FRAMES

  def hand_over(self, radar_lead, made: bool = False) -> None:
    again = self.stop_place is not None  # still the stop that came back
    self._made = made or (self._made and again)
    self._followed_place = float(radar_lead.dRel)
    if not again:
      self._lead_place = self._followed_place
      self._ends = self._model_ends.copy()
      self._begins_anew = False
    self._watching = True
    self._left_count = 0
    self._waits_for_red = False

  @property
  def stop_place(self) -> float | None:
    """m to the stop point of a stop that came back, None for any other."""
    return self._stop_place if self.came_back and self._lead_place is not None else None

  def _filtered(self, ends) -> float:
    ends = list(ends)
    medians = [median(ends[max(k - 2, 0):k + 1]) for k in range(len(ends))][-self.END_FRAMES:]
    return sum(medians) / len(medians)

  def _measure(self, end: float, red: bool, v_ego: float, dt: float) -> None:
    red_again, self._red = not self._red, red
    travelled = v_ego * dt
    limits = [self._filtered(ends) - travelled - 0.5 if ends else 0.0 for ends in (self._ends, self._model_ends)]  # m, as the planner's
    self._model_ends.append(end)
    self._stop_place = max(self._stop_place - self._driven, 0.0)
    self._driven = travelled
    if self._lead_place is None:
      return
    self._lead_place -= travelled
    self._followed_place -= travelled
    self._made |= v_ego < self.STOP_MADE_SPEED
    if not red:
      self._ends = deque((max(e - travelled, 0.0) for e in self._ends), maxlen=self._ends.maxlen)
      return
    self._ends.append(end)
    distances = [max(self._filtered(ends), limit) for ends, limit in zip((self._ends, self._model_ends), limits, strict=True)]
    ratio = np.interp(v_ego * 3.6, [0, 100], [1.0, 0.7])
    stop_distance, further = sorted(distance * np.interp(distance, [0, 50], [1.0, ratio]) for distance in distances)
    if stop_distance <= self.STOP_POINT_KEPT:
      if further > self.STOP_POINT_KEPT:
        self._stop_place = min(self._stop_place, float(further))
      elif red_again or self._watching:  # it came that near meanwhile, and a stop that began now would be there
        self._stop_place = min(self._stop_place, self.STOP_POINT_KEPT)
    elif not self._made or stop_distance < self._stop_place:
      self._stop_place = float(stop_distance)

  def lead_left(self, over: bool, lead_detected: bool, v_ego: float, radar_lead, end: float, red: bool, dt: float,
                stop_x: float, new_stop: float) -> bool:
    """Once per frame. over: a green, the driver's gas or another stop ended what was handed over, as driving past the place
    where the lead stood does. end: m to the model's end. stop_x: the same filtered by the planner. new_stop: m to a signal
    stop that begins in this frame. True: the lead of the handover is gone, and the stop comes back."""
    self._measure(end, red, v_ego, dt)
    gone = self._lead_gone(over, lead_detected, v_ego, radar_lead, red)
    self._begins_anew |= lead_detected and radar_lead.dRel - stop_x < self.LEAD_AT_END
    if self._begins_anew and red and (gone or not lead_detected):
      self._stop_place = min(self._stop_place, max(new_stop, 0.0))
      self._begins_anew = lead_detected  # it would still follow that lead
    return gone

  def _lead_gone(self, over: bool, lead_detected: bool, v_ego: float, radar_lead, red: bool) -> bool:
    if self._lead_place is not None and self._lead_place <= 0.0:
      self._lead_place, self._watching = None, False
    if not self._watching:
      return False
    if over or (lead_detected and v_ego < self.STOOD_SPEED):
      self._lead_place, self._watching = None, False
      return False
    if not lead_detected:
      self._waits_for_red |= v_ego < self.STOP_MADE_SPEED
      return red or not self._waits_for_red
    left = radar_lead.vLead >= self.LEFT_SPEED or radar_lead.dRel >= self._followed_place + self.LEFT_DISTANCE
    self._left_count = self._left_count + 1 if left else 0
    return self._left_count >= self.CONFIRM_FRAMES

  def follows_again(self, radar_lead) -> bool:
    """The 2 m rule may hand a stop that came back to this lead: not when it drives off already (T5)."""
    return not self.came_back or radar_lead.vLead < self.LEFT_SPEED

  def take_back(self) -> float:
    """The distance to the stop point, as if the signal stop had never been handed over."""
    self._watching = False
    self.came_back = True
    return self._stop_place

  def _standing_at_stop(self, model, radar_lead) -> bool:
    if len(model.leadsV3) == 0 or len(model.leadsV3[0].x) == 0 or len(model.leadsV3[0].v) == 0:
      return False
    lead = model.leadsV3[0]
    stop_x = model.position.x[31]
    return bool(lead.prob >= self.PROBABILITY_MIN and abs(lead.v[0]) <= self.SPEED_MAX and
                abs(radar_lead.vLead) <= self.SPEED_MAX and lead.x[0] <= self.DISTANCE_MAX and
                0.0 <= lead.x[0] - stop_x <= self.MAX_GAP and radar_lead.dRel + RADAR_TO_CAMERA - stop_x <= self.MAX_GAP)


def standing_lead_stop_supported(CP) -> bool:
  return is_engine_car_long(CP)


def gas_before_red_supported(CP) -> bool:
  return str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE" and bool(CP.openpilotLongitudinalControl)


class GasBeforeRed:
  """Tell a gas pedal that was already down when the red came from one pressed against the stop (user request 2026-12-24).

  Pressing the gas during a signal stop turns the signals off for 10 s. The stop began on the first red frame and looked at
  the pedal on the next, so a pedal held since the green did the same: 00000345 01:16:43, 40 km/h, gas pressed 3.5 s before
  the red and let go 1.9 s after it with 95 m left; nothing braked and the driver had to, at up to -2.8 m/s^2.

  While such a pedal is held the stop waits instead, and begins on release if the light is still red. It still counts as
  an override below MIN_SPEED (22 of the 24 presses over a red in five routes: alleys, driven through on purpose) and once
  the stop would take more than MAX_DECEL: the driver is going through. One short press right after that release is the
  same foot (0.24 s, 0.95 s later in the drive above); any other press during a stop is an override as before. So is one
  that comes with the red or within QUIET_TIME after an earlier one: it may be aimed at that stop."""
  MIN_SPEED = 30.0 / 3.6  # m/s
  MAX_DECEL = 1.5  # m/s^2
  QUIET_TIME = 2.0  # s without a red before the press
  TAP_WINDOW = 1.5  # s after the release
  TAP_TIME = 0.5  # s

  def __init__(self, dt: float):
    self._dt = float(dt)
    self._gas = False
    self._before_red = False  # this press began before the red
    self._tap = False  # this press is the short one after the release
    self._waited = False  # the stop waited for this press
    self._since_red = self._since_release = np.inf
    self._held = 0.0
    self._tap_left = False

  def update(self, *, gas: bool, brake: bool, red: bool, v_ego: float, stop_distance: float) -> bool:
    """True while the pressed pedal is not an override of the red. `red` is the light or a signal stop under way."""
    if gas and not self._gas:
      self._tap = self._tap_left and self._since_release <= self.TAP_WINDOW + 1e-6
      self._before_red = not red and self._since_red >= self.QUIET_TIME - 1e-6
      self._tap_left = self._waited = False
      self._held = 0.0
    elif not gas and self._gas:
      self._tap_left = self._waited and not self._tap
      self._since_release = 0.0
    self._held += self._dt
    self._since_release += self._dt
    self._since_red = 0.0 if red else self._since_red + self._dt
    if brake or not red:  # the short press after the release is for this red only
      self._tap_left = self._waited = False
    self._gas = bool(gas)
    if not gas or not red:
      return False
    comfortable = v_ego >= self.MIN_SPEED and v_ego ** 2 <= 2.0 * self.MAX_DECEL * stop_distance
    if not comfortable or not (self._before_red or (self._tap and self._held < self.TAP_TIME - 1e-6)):
      self._before_red = self._tap = False  # an override for as long as it is held
      return False
    self._waited = True
    return True


def is_traffic_stop_entry_allowed(steering_angle_deg: float) -> bool:
  """Allow steering angle to suppress only entry into a new signal stop."""
  return abs(float(steering_angle_deg)) < TRAFFIC_STOP_ENTRY_STEERING_LIMIT_DEG


def get_traffic_stop_distance_adjust(configured_adjust: float, v_ego: float,
                                     model_lead_offset: float) -> float:
  """Select the obstacle offset without mixing signal and queued-car semantics."""
  model_lead_offset = float(model_lead_offset)
  if np.isfinite(model_lead_offset) and model_lead_offset > 0.0:
    return model_lead_offset
  return float(configured_adjust) if float(v_ego) > 0.1 else -2.0


def get_traffic_stop_obstacle_distance(stop_distance: float, cruise_obstacle_distance: float,
                                       distance_adjust: float, release_distance: float = 50.0) -> float:
  """Smoothly release the historical cruise-distance mask before a signal stop."""
  signal_obstacle = max(0.0, float(stop_distance) + float(distance_adjust))
  cruise_obstacle = max(0.0, float(cruise_obstacle_distance))
  release_distance = max(0.0, float(release_distance))

  # Historically, a signal obstacle between 50 m and the cruise safe distance
  # was replaced by the cruise obstacle, then exposed all at once at 50 m. Keep
  # that protection at first contact, but progressively expose the real signal
  # obstacle so braking can build before the 50 m boundary.
  if release_distance < signal_obstacle < cruise_obstacle:
    release = float(np.interp(signal_obstacle, [release_distance, cruise_obstacle], [1.0, 0.0]))
    return cruise_obstacle + release * (signal_obstacle - cruise_obstacle)
  return signal_obstacle
