"""Brake for the final stop a moment earlier behind a standing lead (Traverse, user request 2026-12-24).

Coming up slowly behind a car that already stands, the plan fades to -0.13..0 m/s^2 over the last metre and only asks for
the stop below VEgoStopping. By then the friction brake has been let go (17-20 counts, once 0), the car creeps on or even
picks up speed, and the stopping brake then has to be built from nothing: it rolled for 1-1.5 s and stopped with a jerk
(routes 00000341--93eff39330 21:27:04 and 21:27:58, of all the stops in five routes the only two like it).

With the lead standing, at most 1.5 m left to the stop distance, below 0.5 m/s and the plan on its last weak braking, the
target goes down to STOP_ACCEL within 0.35 s; below VEgoStopping the plan asks for the stop as ever. Only the target is
lowered, never shouldStop: LongControl leaves its stopping state with CP.startAccel (+2.0) and ignores a stronger plan in
it, so a lead lost for a frame would have meant gas (Codex review 2026-12-24). A stop with real braking (stronger than
-0.2 m/s^2) reaches VEgoStopping within 0.4 s by itself and is left alone.
"""

import math

MAX_SPEED = 0.5  # m/s
MAX_EXTRA_GAP = 1.5  # m beyond the stop distance; the two stops above began at 1.1 and 1.4 m
MIN_ACCEL_TARGET = -0.2  # m/s^2
LEAD_STANDING_SPEED = 0.15  # m/s
LEAD_STANDING_TIME = 0.3  # s
LEAD_LEAVING_SPEED = 0.3  # m/s
LEAD_LEAVING_DISTANCE = 0.3  # m: more than the radar's 5 cm steps
LEAD_LOST_TIME = 0.3  # s after the last good measurement of the lead before the brake is let go again
STOP_ACCEL = -0.35  # m/s^2, or StoppingAccel when that is weaker
STOP_ACCEL_RATE = 1.0  # m/s^3: about 7 brake counts per command


def lead_stop_early_supported(CP) -> bool:
  return str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE" and bool(CP.openpilotLongitudinalControl)


class LeadStopEarly:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.accel = None  # the target asked for, None when it asks for nothing
    self.track_id = -1
    self.standing_since = None  # radar time of the first measurement of the lead standing
    self.closest = 0.0
    self.last_seen = 0.0  # radar time of the last good measurement

  def update(self, *, allowed: bool, v_ego: float, a_target: float, should_stop: bool, lead, stop_distance: float,
             t_radar: float, now: float, radar_ok: bool, stopping_accel: float = STOP_ACCEL) -> float | None:
    """The target to go down to on top of the plan, or None. `t_radar` is when the radar measured the lead, on `now`'s
    clock. Speed, distance and plan are looked at only to begin: letting go again when one of them is crossed would let
    the car creep on, and the plan itself gets stronger from the lowered target. Once begun it lasts until the car stands,
    the lead leaves or the driver takes over, and never asks for more than STOP_ACCEL."""
    if not allowed or not (math.isfinite(v_ego) and math.isfinite(a_target)) or v_ego <= 0.0:
      self.reset()
      return None

    seen = radar_ok and 0.0 <= now - t_radar <= LEAD_LOST_TIME and lead.status and lead.radar and \
      lead.radarTrackId >= 0 and math.isfinite(lead.dRel) and math.isfinite(lead.vLead)
    if self.accel is None:
      if not seen or abs(lead.vLead) > LEAD_STANDING_SPEED:
        self.reset()
        return None
      if self.standing_since is None or lead.radarTrackId != self.track_id:
        self.standing_since, self.track_id = t_radar, lead.radarTrackId
      if should_stop or v_ego >= MAX_SPEED or not MIN_ACCEL_TARGET <= a_target <= 0.0 or \
         lead.dRel > stop_distance + MAX_EXTRA_GAP or t_radar - self.standing_since < LEAD_STANDING_TIME - 1e-3:
        return None
      self.accel, self.closest = a_target, lead.dRel

    if seen:
      self.last_seen = t_radar
      self.closest = min(self.closest, lead.dRel)
      if lead.vLead > LEAD_LEAVING_SPEED or lead.dRel > self.closest + LEAD_LEAVING_DISTANCE:
        self.reset()
        return None
    elif now - self.last_seen > LEAD_LOST_TIME:
      self.reset()
      return None
    self.accel = max(self.accel - STOP_ACCEL_RATE * self.dt, max(STOP_ACCEL, stopping_accel))
    return self.accel
