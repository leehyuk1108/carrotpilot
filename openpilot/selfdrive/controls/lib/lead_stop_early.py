"""Begin the final stop a moment earlier behind a standing lead (Traverse, user request 2026-12-24).

Coming up slowly behind a car that already stands, the plan fades to -0.13..0 m/s^2 over the last metre and only asks for
the stop below VEgoStopping. By then the friction brake has been let go (17-20 counts, once 0), the car creeps on or even
picks up speed, and the stopping brake then has to be built from nothing: it rolled for 1-1.5 s and stopped with a jerk
(routes 00000341--93eff39330 21:27:04 and 21:27:58, of all the stops in five routes the only two like it).

With the lead standing, at most 1.5 m left to the stop distance, below 0.5 m/s and the plan on its last weak braking, the
stop may as well begin now. A stop with real braking (stronger than -0.2 m/s^2) reaches VEgoStopping within 0.4 s by
itself and is left alone.
"""

import math

MAX_SPEED = 0.5  # m/s
MAX_EXTRA_GAP = 1.5  # m beyond the stop distance; the two stops above began at 1.1 and 1.4 m
MIN_ACCEL_TARGET = -0.2  # m/s^2
LEAD_STANDING_SPEED = 0.15  # m/s
LEAD_STANDING_TIME = 0.3  # s
LEAD_LEAVING_SPEED = 0.3  # m/s
LEAD_LEAVING_DISTANCE = 0.3  # m: more than the radar's 5 cm steps


def lead_stop_early_supported(CP) -> bool:
  return str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE" and bool(CP.openpilotLongitudinalControl)


class LeadStopEarly:
  def __init__(self, dt: float):
    self.dt = dt
    self.active = False
    self.reset()

  def reset(self) -> None:
    self.active = False
    self.standing_time = 0.0
    self.track_id = -1
    self.closest = 0.0

  def update(self, *, allowed: bool, v_ego: float, a_target: float, should_stop: bool, lead, stop_distance: float) -> bool:
    """True while the stop is to be asked for on top of the plan. Once begun it holds until the lead leaves (or is gone),
    so that the metre left over is not crept up in a second go; the plan decides from there on."""
    if not allowed or not lead.status or not lead.radar or lead.radarTrackId < 0 or \
       not all(math.isfinite(x) for x in (v_ego, a_target, lead.dRel, lead.vLead)):
      self.reset()
      return False

    if self.active:
      self.closest = min(self.closest, lead.dRel)
      if lead.vLead > LEAD_LEAVING_SPEED or lead.dRel > self.closest + LEAD_LEAVING_DISTANCE:
        self.reset()
      return self.active

    if lead.radarTrackId != self.track_id or abs(lead.vLead) > LEAD_STANDING_SPEED:
      self.standing_time = 0.0
      self.track_id = lead.radarTrackId
    if abs(lead.vLead) <= LEAD_STANDING_SPEED:
      self.standing_time += self.dt

    if not should_stop and self.standing_time >= LEAD_STANDING_TIME - 1e-6 and 0.0 < v_ego < MAX_SPEED and \
       MIN_ACCEL_TARGET <= a_target <= 0.0 and lead.dRel <= stop_distance + MAX_EXTRA_GAP:
      self.active = True
      self.closest = lead.dRel
    return self.active
