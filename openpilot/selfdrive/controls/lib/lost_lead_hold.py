"""Keep the stop behind a near lead that drops out of radarState while the model still sees a car there (Traverse, user
report 2026-12-26: "it lets go of the brake, drives on and then stops").

Without leadOne the plan has a clear road at once. In a curved queue the lead 5.1 m ahead dropped out for 1.6 s with the car
standing: the brake went to 0, the gas followed 0.8 s later, and the car drove at the lead until the driver braked at 2.3 m
(0000035b 18:55:14, and again 18:55:17 at 2.5 km/h). The model saw the car ahead with a probability of 0.32-0.98 throughout.
In the logs of 2026-12-23..26 a near, slow lead dropped out 36 times with openpilot standing or below 2 m/s; every time the
same car was back within 1.7 s.

The planner's copy of radarState keeps such a lead, taken as standing where it was last measured, until radarState has a lead
again, the model sees an empty road or the lead driving off, the driver presses the gas, the car is faster than EGO_MAX_SPEED,
or it has not been seen there for HOLD_TIME: a car the radar code leaves out for longer is not in the way.

What the model does not know (a car it is not sure of, no message) is no empty road. Without a radar point leadOne is the
camera's estimate, and one frame of it may be 1.1 m/s fast or 3.5 m further away: what the radar measured stays, only nearer where
the camera sees it nearer. What speaks against the lead has to say the same thing for SURE_TIME without a break, and a look at the
lead in its place is such a break (Codex 2026-12-26).
radarState itself is unchanged: LongControl, the screens and the alerts see what the radar sees."""
import math

from openpilot.selfdrive.controls.radar_constants import RADAR_TO_CAMERA

EGO_MAX_SPEED = 2.0  # m/s
LEAD_MAX_DISTANCE = 9.0  # m
LEAD_MAX_SPEED = 1.0  # m/s: a lead that drives off is lost for good
KNOWN_TIME = 0.2  # s the lead was there before it dropped out
HOLD_TIME = 5.0  # s
MODEL_PROB = 0.5  # the model sees a car
SAME_GAP = 2.0  # m around the lead's place: the same car
NOISE_GAP = 0.5  # m the camera's estimate of a standing car wanders
CLEAR_PROB = 0.2  # it sees none. The lost leads above never went below 0.32, one that turned off went to 0.01
LEAVING_SPEED = 1.5  # m/s, the camera's
LEAVING_GAP = 5.0  # m behind the lead that dropped out: that is another car
SURE_TIME = 0.5  # s
MAX_FRAME_GAP = 0.3  # s without a planner frame, or without a valid radarState
MIN_DISTANCE = 0.5  # m


def lost_lead_hold_supported(CP) -> bool:
  return str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE" and bool(CP.openpilotLongitudinalControl)


class LostLeadHold:
  def __init__(self):
    self._last = None
    self._clear()

  def _clear(self) -> None:
    self.active = False
    self._known = 0.0  # s of the near, slow lead
    self._lead = None  # its last measurement
    self._distance = 0.0  # m to it now
    self._measured = False  # by the radar, since it was first seen
    self._unseen = 0.0  # s since it was last seen there
    self._invalid = 0.0  # s
    self._against, self._against_time = None, 0.0  # what speaks against it now, and for how long

  def _sure(self, against, elapsed: float) -> bool:
    self._against_time = elapsed + (self._against_time if against == self._against else 0.0)
    self._against = against
    return against is not None and self._against_time >= SURE_TIME - 1e-6

  def _see(self, lead, elapsed: float) -> bool:
    """A valid leadOne. True: the planner gets it as it is. What the radar measures is so, and what the camera sees until the
    radar has measured the lead. After that it is an estimate: about there or nearer the planner has it at once, anything else
    after SURE_TIME."""
    finite = math.isfinite(lead.dRel) and math.isfinite(lead.vLead)
    there = self._lead is None or (finite and lead.dRel <= self._distance + SAME_GAP)  # or nearer
    slow = finite and 0.0 < lead.dRel <= LEAD_MAX_DISTANCE and abs(lead.vLead) <= LEAD_MAX_SPEED
    if self._measured and not lead.radar:
      nearer = finite and lead.dRel < self._distance
      about_there = slow and abs(lead.dRel - self._distance) <= NOISE_GAP
      # nearer also after a second of its own way: a car that cuts in, not one frame of a wrong speed (Codex 2026-12-26)
      at_once = about_there or (finite and lead.dRel + max(lead.vLead, 0.0) <= self._distance)
      sure = self._sure("there" if about_there else "nearer" if nearer else "further", elapsed)
      if slow and there:
        self._known += elapsed
        if sure or nearer or about_there:  # what the planner does not take yet is no look at the lead
          self._unseen = 0.0
      if sure and not (slow and there):
        self._clear()
      elif sure and nearer:
        self._lead, self._distance = lead, float(lead.dRel)
      return sure or at_once
    if slow and (there or lead.radar):
      self._known += elapsed
      self._unseen = 0.0
      self._sure(None, elapsed)
      self._lead, self._distance = lead, float(lead.dRel)
      self._measured = bool(lead.radar)
    elif (lead.radar and not (there and finite and lead.vLead < LEAVING_SPEED)) or self._sure("leaves", elapsed):
      self._clear()
    return True

  def update(self, radar_state, *, allowed: bool, valid: bool, v_ego: float, model_lead, now: float):
    """radar_state, or a copy with the lead that dropped out. valid: radar_state and v_ego are. model_lead: a valid modelV2's
    leadsV3[0], or None. now: planner clock."""
    elapsed = 0.0 if self._last is None else now - self._last
    self._last = now
    if not allowed or not math.isfinite(v_ego) or not 0.0 <= elapsed <= MAX_FRAME_GAP:
      self._clear()
      return radar_state
    self.active = False
    self._distance = max(self._distance - max(v_ego, 0.0) * elapsed, MIN_DISTANCE)
    self._unseen += elapsed
    self._invalid = 0.0 if valid else self._invalid + elapsed
    if self._invalid > MAX_FRAME_GAP + 1e-6:
      self._clear()
      return radar_state
    lead = radar_state.leadOne
    if lead.status:
      if not valid:
        self._sure(None, elapsed)  # nothing goes on over it
        return radar_state
      if self._see(lead, elapsed):
        return radar_state

    if self._lead is None or self._known < KNOWN_TIME - 1e-6 or abs(v_ego) > EGO_MAX_SPEED:
      self._clear()
      return radar_state
    against = None
    if model_lead is not None:
      if model_lead.prob < CLEAR_PROB:
        against = "clear"
      elif model_lead.prob >= MODEL_PROB and len(model_lead.v) and len(model_lead.x) and (
          model_lead.v[0] >= LEAVING_SPEED or model_lead.x[0] - RADAR_TO_CAMERA >= self._distance + LEAVING_GAP):
        against = "away"
    if self._unseen >= HOLD_TIME - 1e-6 or (not lead.status and self._sure(against, elapsed)):
      self._clear()
      return radar_state
    self.active = True
    return self._with_lead(radar_state, v_ego)

  def _with_lead(self, radar_state, v_ego: float):
    output = radar_state.as_builder() if hasattr(radar_state, "as_builder") else radar_state.as_reader().as_builder()
    output.leadOne = self._lead
    held, seen = output.leadOne, radar_state.leadOne
    sees = seen.status and math.isfinite(seen.dRel)
    held.dRel = min(self._distance, max(float(seen.dRel), MIN_DISTANCE)) if sees else self._distance
    held.vRel = -float(v_ego)
    held.vLead = held.vLeadK = 0.0
    held.aLead = held.aLeadK = held.jLead = 0.0
    return output
