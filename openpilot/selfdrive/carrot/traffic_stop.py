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


def model_stop_rest(model, v_ego: float) -> float:
  """m that the model still rolls on after its path, which ends 10 s ahead, before it stands.

  A stop further away than 10 s ends in the path at a speed, and the car stopped at that end, short of the place meant. The model
  slows down with v ~ distance^0.6: that gives its end speed within 0.1 of the present one in 2,700 frames of the stops of
  2026-12-29 and 30, at 4-70 km/h. Coming up to a red at 16 km/h (0000036f 20:31:23) the ends were 13-16 m behind a standing car,
  with the rest 8-11 m, which is where the model then ended. Fast, that place still moves by far more than the rest."""
  end, speed = float(model.position.x[31]), float(model.velocity.x[31])
  if not (np.isfinite(end) and np.isfinite(speed)) or end <= 0.0 or v_ego < 0.5:
    return 0.0
  left = float(np.clip(speed / v_ego, 0.0, 0.5)) ** (1.0 / 0.6)  # of the way to where the model stands
  return min(end * left / (1.0 - left), float(np.interp(v_ego * 3.6, [25.0, 40.0], [5.0, 0.0])))


class StandingLeadStop:
  """Where the car stands that a signal stop comes up behind (user request 2026-12-25, user report 2026-12-30).

  A red without a lead makes the stop point the model's end. A car seen standing there afterwards counted only within 2 m of
  that point, but the model ends 3-9 m behind a standing car, measured with its own lead: 0000034e 14:23:52, at the red the
  lead was lost at 50 m and came back at 46 m, the end stayed 7-9 m short of it, and as the plan brakes harder than the model
  expects it fell further back: the car stopped 14.1 m behind (12.0 m on 2026-12-24 01:31). Cars more than 9 m past the end
  were left out here at first, and the ends that moved about could only bring the stop nearer: 15.4, 14.2 and 12.6 m behind
  again on 2026-12-30.

  The signal stop stays as it is, with its own stop point. This only says where that car stands, and SignalStopLine makes the
  stop without keeping room for a car that may stand short of it. Nothing changes hands when the lead is
  lost, drives off or comes back: its place is taken once for each stop, while still driving up to it, and is a place on the
  road: it only comes nearer, also when the car there creeps on (Codex review AC1), another one is seen (AC2, AD2, AE2) or a
  nearer one comes and goes (AD1). One that passes by, or was seen for a moment only, does not bring it nearer than the model's
  own stop: the plan brakes for it as long as it is there, and it leaves no wall behind. A stop almost made or braked hard is left
  alone (AE1). The model must see the car and the plan follow it (radarState), the same one all the time."""
  PROBABILITY_MIN = 0.9
  SPEED_MAX = 1.0  # m/s
  DISTANCE_MAX = 50.0  # m, further away the model's end still moves by more than the gap, and the plan eases the stop in
  CONFIRM_FRAMES = 5
  CONFIRM_SPEED_MIN = 5.0  # m/s, slower the stop has too little road left to be moved (AE1)
  CONFIRM_DECEL_MAX = 2.0  # m/s^2, a stop that already has to brake harder is left alone
  CONFIRM_STEP_MAX = 2.0  # m a standing car may be off the place it was seen at a frame before, else it is another one (AE2)
  END_LAG = 0.4  # s the filtered end is behind (update_stop_dist: median of 3, mean of 15, at 20 Hz)
  END_MARGIN = 2.0  # m before the model's end, up to which a car that does not stand there can bring the place nearer

  def __init__(self):
    self._count = 0
    self._nearer = 0  # frames in a row with the same standing car nearer than the place
    self._nearer_at = np.inf  # m to that car in the last frame
    self._track = None
    self._last = 0.0  # m to the car in the last frame
    self._ends = deque(maxlen=3)  # m to the model's end in the last frames: one alone can be 3-10 m off
    self._seen = np.inf  # m to the nearest place the car was seen at while it is being confirmed
    self._place = None  # m to the car, as radarState has it; None: no car confirmed in this stop, 0: passed

  def update(self, stopping: bool, red: bool, v_ego: float, model, radar_state, end: float, dt: float) -> None:
    """Once per frame. stopping: a signal stop is under way. end: m to the model's end, filtered."""
    last_end = float(model.position.x[31])
    if np.isfinite(last_end):
      self._ends.append(last_end)
    last_end = float(np.median(self._ends)) - v_ego * dt if self._ends else 0.0
    self._seen -= v_ego * dt
    self._last -= v_ego * dt
    self._nearer_at -= v_ego * dt
    if not stopping:
      self._place, self._nearer = None, 0
    elif self._place is not None:
      self._place -= v_ego * dt
    # The filtered end is behind, and the last frames' one alone can be off: the nearer of the two (AD3)
    end = min(end - v_ego * self.END_LAG, last_end) if np.isfinite(end) else last_end
    lead = radar_state.leadOne
    easy = v_ego >= self.CONFIRM_SPEED_MIN and v_ego ** 2 <= 2.0 * self.CONFIRM_DECEL_MAX * max(end, 0.1)
    ready = stopping and red and lead.status and easy and self._standing_at_stop(model, lead)
    track = (lead.radar, lead.radarTrackId) if ready else None  # a lead only the camera sees has no number
    if track is None or track != self._track or abs(lead.dRel - self._last) > self.CONFIRM_STEP_MAX:
      self._count, self._seen = 0, np.inf
    self._track, self._last = track, float(lead.dRel)
    if ready:
      self._count += 1
      self._seen = min(self._seen, float(lead.dRel))
      if self._place is None and self._count >= self.CONFIRM_FRAMES:
        self._place = self._seen
    if self._place is not None:
      # Any car the plan sees nearer than that place moves it there for good, at any speed of ours (AD1), if it stands there
      cars = [(float(one.dRel), abs(one.vLead) <= self.SPEED_MAX) for one in (lead, radar_state.leadTwo) if one.status and np.isfinite(one.dRel)]
      standing = min((place for place, stands in cars if stands), default=np.inf)
      if standing >= self._place or abs(standing - self._nearer_at) > self.CONFIRM_STEP_MAX:
        self._nearer = 0
      self._nearer_at = standing
      self._nearer += standing < self._place
      nearest = max(min((place for place, _ in cars), default=np.inf), end - self.END_MARGIN)
      self._place = max(0.0, min(self._place, nearest, standing if self._nearer >= self.CONFIRM_FRAMES else np.inf))

  @property
  def place(self) -> float | None:
    """m to the car seen standing there in this stop, None: none was."""
    return self._place

  def _standing_at_stop(self, model, radar_lead) -> bool:
    if len(model.leadsV3) == 0 or len(model.leadsV3[0].x) == 0 or len(model.leadsV3[0].v) == 0:
      return False
    lead = model.leadsV3[0]
    return bool(lead.prob >= self.PROBABILITY_MIN and abs(lead.v[0]) <= self.SPEED_MAX and
                abs(radar_lead.vLead) <= self.SPEED_MAX and radar_lead.dRel <= self.DISTANCE_MAX and
                model.position.x[31] <= lead.x[0] <= self.DISTANCE_MAX)


class SignalStopLine:
  """Make a signal stop where the model would stop, when no car stands there (user report 2026-12-27).

  The plan keeps StopDistanceCarrot to every obstacle, also to the stop point of a red. So without a lead the car aimed 6.5 m
  before the place where the model would stop, less TrafficStopDistanceAdjust, although nothing stands there. And as that needs
  more braking than the model expects, its end came nearer all the way. In the six such stops of 2026-12-26 the end was 2-11 m past
  the place where the car then stopped, seen from 45 m before it; in three with a stop line that was 12-16 m from the camera.

  Here the obstacle for the plan is moved on by the distance it keeps, so that the car stops at the model's end, moved back by
  TrafficStopDistanceAdjust, but by MARGIN at least. An end that comes nearer is followed at once as far as DECEL gets there, and
  all the way once it stays; one that moves away counts once it stays.

  Once a car was seen that may stand short of that place, the rest of this stop is made as before: the distance that the plan
  keeps is room for a car that is lost again. In four of those six stops, the ones looked at, none was seen. With a car of which
  is known where it stands (StandingLeadStop) no such room is needed: the stop is a little past the model's end, and never nearer
  to that car than StopDistanceCarrot.

  The plan also braked harder than the model all the way, by 25-60 %: it keeps a time gap to the stop point as to a car, so it
  slows down early and creeps the last metres. The slower car made the model end nearer, and that the plan slow down again. In the
  ten stops of 2026-12-29 and 30 the car stood 2-9 m short of where the model had wanted to stop, up to 11 m before the stop line.
  BRAKE is the hardest braking that a stop needs, and that of the model's own path within 0.2 m/s^2: the plan gets it as a limit."""
  MARGIN = 1.5  # m before the end at least: the plan may run past its aim by 0.6 m, and the end may still come nearer
  KEEP = 3.0  # s that a car is kept in mind without a red, or that it was seen before one
  ENDS_KEEP = 1.0  # s that a light may be misread in the middle of a stop. After more the next red is another one
  ENDS_NEAR = 11  # frames of a red that say where it ends, and more than half of which show that it has come nearer to stay
  SLOW = 2.5  # m/s
  DECEL = 2.0  # m/s^2: no more for a place that has only just come nearer, and what a slow car ahead brakes with at least
  PROBABILITY_MIN = 0.5  # of a car that only the camera sees
  # Far away and fast the aim is short of the end, as e2eStop has it: the plan brakes late and hard for a place that stays put
  EASE_DISTANCE = 50.0  # m
  EASE_RATIO = 0.7  # of the distance, at that distance and 100 km/h
  END_LAG = 0.4  # s the filtered end is behind (update_stop_dist: median of 3, mean of 15, at 20 Hz)
  FIRM_DECEL = 2.0  # m/s^2, the plan brakes later than a stop that needs more than this, and ends further on than aimed
  FIRM_MARGIN = 3.0  # m more before the end for each m/s^2 above that
  FARTHER_RATE = 5.0  # m/s the place follows an end that moves away
  FARTHER_SPEED_MIN = 5.0  # m/s, slower the end only says where this braking ends
  SPEED_MIN = 3.0  # m/s, slower a firm stop is as good as made, and that margin goes until CREEP
  CREEP = 1.0  # m/s, slower the car is not told to let the brake go for a place farther on
  CAR_NEAR, CAR_FAR = 10.0, 14.0  # m from the model's end to a standing car: up to the first the model stops behind that car. From the
  # second on that car may stand beyond a stop line
  CAR_CLOSER = 2.0  # m past the end behind such a car. The lines in the pictures of those stops were 2-4 m past it
  BRAKE = 1.15  # times an even braking to the place: a little more at first, less at the end
  BRAKE_LAG = 0.2  # s until the car brakes as told
  BRAKE_LEAST = 0.4  # m/s^2 that are always allowed
  BRAKE_MODEL = 0.2  # m/s^2 less than the model asks for at most: it stops at its end, which is nearer than the place behind a car
  BRAKE_MOST = 3.0  # m/s^2: a stop that needs more has no limit

  def __init__(self):
    self._ends = deque(maxlen=7)  # m to where the model would have stopped in the last frames: its end and the rest
    self._rests = deque(maxlen=7)  # m of that beyond the end
    self._red_ends = deque(maxlen=31)  # the same, of this red only: up to 15 can be wrong, as with a light taken for green
    self._line = None  # m to the obstacle for a stop at the end; None: no signal stop
    self._far = np.inf  # m that it can be ahead at most: where the end was most of the time, and it does not move away at will
    self._slowed = False  # this stop has begun faster than SPEED_MIN
    self._slow_limit = np.inf  # m to an obstacle that lets the brake go, for a car that has slowed below CREEP
    self._car = False  # a car was seen on the way to this red
    self._end = 0.0  # m to the model's end, the nearer of what the last frames say
    self._back = 0.0  # m that the car stops after it (before it: negative) without a car there
    self._aim = self._comfortable = 0.0  # m to an obstacle for a stop at the end as it is now, and to one that DECEL stops for
    self._since_stop = self._since_red = self._since_car = np.inf  # s

  def update(self, stopping: bool, red: bool, gas: bool, v_ego: float, model, radar_state, end: float, configured_adjust: float,
             follow_distance: float, stop_distance: float, dt: float) -> None:
    """Once per frame. stopping: a signal stop is under way. gas: the driver goes on by himself. end: m to the model's end, filtered.
    follow_distance: m the plan keeps to a standing car at this speed, stop_distance: the same once stopped."""
    self._since_stop = 0.0 if stopping else self._since_stop + dt
    self._since_red = 0.0 if stopping or red else self._since_red + dt
    last_end = float(model.position.x[31])
    if self._since_stop > self.ENDS_KEEP:
      self._red_ends.clear()
    if np.isfinite(last_end):
      self._rests.append(model_stop_rest(model, v_ego))
      self._ends.append(last_end + self._rests[-1])
      if stopping and red:
        self._red_ends.append(self._ends[-1])
    for ends in (self._ends, self._red_ends):
      for i in range(len(ends)):
        ends[i] -= v_ego * dt
    # The filtered end is behind, and the last frames' one alone can be off: the nearer of the two
    near = float(np.median(self._ends)) if self._ends else 0.0
    if self._rests and np.isfinite(end):
      near = min(end + float(np.median(self._rests)) - v_ego * self.END_LAG, near)
    stays, mostly = near, np.inf
    if len(self._red_ends) >= self.ENDS_NEAR:
      most = float(np.median(self._red_ends))
      stays = min(most, float(np.median(list(self._red_ends)[-self.ENDS_NEAR:])))
      if len(self._red_ends) >= 2 * self.ENDS_NEAR - 1:  # the first of a red can be wrong
        mostly = most
    # With a lead the light is not looked at: a slow one counts at any time, a faster one if it could still stop for this red
    end_known = max(near, stays) if self._since_red <= self.KEEP else 0.0
    slow = any(speed <= self.SLOW or place + speed ** 2 / (2.0 * self.DECEL) <= end_known + stop_distance
               for place, speed in self._cars(model, radar_state))
    self._since_car = np.inf if gas else 0.0 if slow else self._since_car + dt
    if gas or self._since_red > self.KEEP:
      self._car = False
    if not stopping:
      self._line, self._far, self._slowed, self._slow_limit = None, np.inf, False, np.inf
      return
    self._car |= self._since_car <= self.KEEP
    self._end = min(near, stays)
    self._back = min(float(configured_adjust), -self.MARGIN)

    def aim(end: float) -> float:
      ease = np.interp(end, [0.0, self.EASE_DISTANCE], [1.0, np.interp(v_ego * 3.6, [0.0, 100.0], [1.0, self.EASE_RATIO])])
      firm = max(0.0, v_ego ** 2 / (2.0 * max(end, 0.1)) - self.FIRM_DECEL) * np.interp(v_ego, [self.CREEP, self.SPEED_MIN], [0.0, 1.0])
      return end * ease + self._back - self.FIRM_MARGIN * firm + stop_distance

    self._comfortable = v_ego ** 2 / (2.0 * self.DECEL) + stop_distance
    self._aim = max(aim(min(near, stays)), min(self._comfortable, aim(stays)))
    farther = ((self.FARTHER_RATE if v_ego >= self.FARTHER_SPEED_MIN else 0.0) - v_ego) * dt
    self._far = min(aim(mostly) if mostly < np.inf else np.inf, self._far + farther)
    self._slowed |= v_ego >= self.SPEED_MIN
    self._slow_limit = follow_distance if self._slowed and v_ego < self.CREEP else np.inf
    self._far = min(self._far, self._slow_limit)
    self._line = min(self._aim, self._far)

  def _obstacle(self, car: float | None) -> float:
    """m to the obstacle for the plan. car: m to one that is known to stand there, None: none is."""
    if car is None:
      return max(0.0, self._line)
    closer = np.interp(car + RADAR_TO_CAMERA - self._end, [self.CAR_NEAR, self.CAR_FAR], [self.CAR_CLOSER - self._back, 0.0])
    return max(0.0, min(self._line + float(closer), self._slow_limit, car))

  def stop_distance(self, stop_distance: float, configured_adjust: float, model_lead_offset: float, car: float | None = None) -> float:
    """m to the stop point for the plan, which adds its own adjustment to it. car: m to one that is known to stand there."""
    if self._line is None:
      return stop_distance
    # The plan picks that adjustment by its own speed, which may be on the other side of a standstill: the larger of the two
    adjust = max(get_traffic_stop_distance_adjust(configured_adjust, v_ego, model_lead_offset) for v_ego in (0.0, 1.0))
    if car is not None or not self._car:
      return self._obstacle(car) - adjust
    # As before. The car may be faster here than it would have been, and has no reason to brake hard for a car that is not in sight
    return max(0.0, min(self._aim, max(stop_distance + adjust, self._comfortable))) - adjust

  def accel_min(self, v_ego: float, stop_distance: float, model_accel: float, leads, car: float | None = None) -> float | None:
    """m/s^2: the hardest braking that this stop needs, None: no limit. stop_distance: m that the plan keeps to an obstacle once
    stopped, model_accel: what the model asks for, leads: those that the plan follows. The stop must be made before each of them."""
    if self._line is None or (self._car and car is None):
      return None
    place = self._obstacle(car) - stop_distance
    if any(lead.status and not lead.dRel - stop_distance >= place for lead in leads):
      return None
    place -= v_ego * self.BRAKE_LAG
    if not place > 0.0 or v_ego ** 2 > 2.0 * self.BRAKE_MOST * place or not np.isfinite(model_accel):
      return None
    return min(-self.BRAKE_LEAST, -self.BRAKE * v_ego ** 2 / (2.0 * place), float(model_accel) + self.BRAKE_MODEL)

  def _cars(self, model, radar_state) -> list[tuple[float, float]]:
    """m to it from the front bumper and m/s."""
    cars = [(float(one.dRel), float(one.vLead)) for one in (radar_state.leadOne, radar_state.leadTwo) if one.status]
    lead = model.leadsV3[0] if len(model.leadsV3) > 0 else None
    if lead is not None and len(lead.x) > 0 and len(lead.v) > 0 and lead.prob >= self.PROBABILITY_MIN:
      cars.append((float(lead.x[0]) - RADAR_TO_CAMERA, float(lead.v[0])))
    return cars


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
