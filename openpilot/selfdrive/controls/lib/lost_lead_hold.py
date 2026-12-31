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

The camera may also see a lead several metres too far away for as long as it stands there. Behind a motorcycle at a red light the
radar lost it at 5.2 m after 1.5 s, the camera said 8.3-8.9 m, and the car let go of the brake and rolled at it until the driver
braked (00000370 13:36:31, 2026-12-31, user report; again 13:36:55, when the camera's 6.3 m wandered to 7.5 m). So the camera is
compared with the camera: a lead that it sees standing where it has seen it all along has not moved, and what the radar measured
stays, for as long as that lasts. LEAVING_GAP or more behind the radar's place it is another car, though (once the radar had
something at 3.4 m and the camera a car at 17 m). In 33 stops of 2026-12-23..31 the camera's estimate of a standing lead wandered
less than 0.9 m in 99 % of the time, and in 951 s of them it was never faster than MOVE_SPEED for SURE_TIME: that is a lead that
moves. The planner has it at once then, and the place moves on by the way at the speed that the camera sees: its distances wander
(Codex 2026-12-31).
- A radar point further away while the car stands is the car in front of the motorcycle that the radar lost, also when that car
  drives off first. When it is the lead itself that drives off, the camera sees it moving.
- What the camera is not sure of for less than SURE_TIME does not hand the place over to such a radar point (Codex 2026-12-31).
- With no radar point at all the lead stays where the camera saw it once both cars have stood for SETTLE_TIME.
- The lead is kept in mind while openpilot is off, so that it is known when the driver engages behind it: over SAME_GAP of the car's
  own way at most, and a new one only while the car stands (Codex 2026-12-31).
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
STANDING_SPEED = 0.1  # m/s, of the own car
CREEP_SPEED = 0.5  # m/s, the camera's: slower than that is a standing car (99 % of the time below 0.13)
MOVE_SPEED = 0.15  # m/s, the camera's: a lead that moves, when it goes on for SURE_TIME
SETTLE_TIME = 1.0  # s that the car has stood behind a lead that only the camera has seen


def lost_lead_hold_supported(CP) -> bool:
  return str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE" and bool(CP.openpilotLongitudinalControl)


class LostLeadHold:
  def __init__(self):
    self._last = None
    self._moving = 0.0  # s that the camera has seen the car ahead move
    self._moved = 0.0  # m that it has made meanwhile
    self._seen = None  # m to it as the camera saw it last
    self._clear()

  def _clear(self) -> None:
    self.active = False
    self._known = 0.0  # s of the near, slow lead
    self._lead = None  # its last measurement
    self._distance = 0.0  # m to it now
    self._measured = False  # by the radar, since it was first seen
    self._rests = False  # it did at the last measurement
    self._alone = 0.0  # s that only the camera has seen it
    self._unseen = 0.0  # s since it was last seen there
    self._invalid = 0.0  # s
    self._against, self._against_time = None, 0.0  # what speaks against it now, and for how long
    self._camera = None  # m to it as the camera sees it, right or wrong
    self._still = 0.0  # s that the car has stood
    self._placed = 0.0  # s that the lead has been seen in this place
    self._before = None  # m to the place it had before, while this one is not known for KNOWN_TIME
    self._way_off = 0.0  # m that the car has made with openpilot off

  def _learn(self, distance: float, elapsed: float) -> None:
    """The furthest of late: the radar has it in its place, so the camera's estimate of it is a wrong one that may come back."""
    if self._camera is None or distance > self._camera:
      self._camera = distance
    else:
      self._camera += (distance - self._camera) * min(elapsed / SETTLE_TIME, 1.0)

  def _stays(self, elapsed: float) -> None:
    self._placed += elapsed
    if self._placed >= KNOWN_TIME - 1e-6:
      self._before = None

  def _place(self, lead, elapsed: float) -> None:
    if self._lead is not None and abs(lead.dRel - self._distance) <= NOISE_GAP:
      self._stays(elapsed)
    else:
      if self._lead is not None and self._placed >= KNOWN_TIME - 1e-6:
        self._before = self._distance
      self._placed = 0.0
    self._rests = abs(lead.vLead) <= CREEP_SPEED
    self._lead, self._distance, self._moved = lead, float(lead.dRel), 0.0

  def _in_place(self, distance: float, speed: float) -> bool:
    """The camera sees a standing car where it has seen the lead so far (or where it sees it first), or nearer."""
    seen = distance if self._camera is None else self._camera
    return math.isfinite(distance) and abs(speed) <= CREEP_SPEED and self._moving < SURE_TIME - 1e-6 and \
      0.0 < distance <= max(seen, self._distance) + SAME_GAP and distance < self._distance + LEAVING_GAP - 1e-3

  def _sure(self, against, elapsed: float) -> bool:
    self._against_time = elapsed + (self._against_time if against == self._against else 0.0)
    self._against = against
    return against is not None and self._against_time >= SURE_TIME - 1e-6

  def _see(self, lead, model, learn: bool, engaged: bool, elapsed: float) -> bool:
    """A valid leadOne. True: the planner gets it as it is. What the radar measures is so, and what the camera sees until the
    radar has measured the lead or the car has stood behind it for SETTLE_TIME. After that it is an estimate: about there or nearer
    the planner has it at once, somewhere else after SURE_TIME, and further away but in its place never. model: the distance and
    speed of the car that the model is sure of, or None. learn: a lead that is not known yet may be one."""
    finite = math.isfinite(lead.dRel) and math.isfinite(lead.vLead)
    there = self._lead is None or (finite and lead.dRel <= self._distance + SAME_GAP)  # or nearer
    slow = finite and 0.0 < lead.dRel <= LEAD_MAX_DISTANCE and abs(lead.vLead) <= LEAD_MAX_SPEED
    known = self._lead is not None and self._known >= KNOWN_TIME - 1e-6
    settled = known and self._still >= SETTLE_TIME - 1e-6
    moves = self._moving >= SURE_TIME - 1e-6
    # further away than the lead: the lead that drives off, or the car in front of it
    if lead.radar and finite and not there and self._placed >= SURE_TIME - 1e-6 and \
       (settled or (known and self._measured and (self._still > 0.0 or not engaged))):
      if not moves and self._rests and model is not None and self._in_place(*model):
        self._sure(None, elapsed)
        self._unseen = 0.0
        return False
      if not moves and not self._sure("behind", elapsed):
        return False
      self._clear()
    if not lead.radar and (self._measured or settled):
      # what the radar has just measured is better known than how far away the camera thinks it is, also when it moves (Codex 2026-12-31)
      self._alone += elapsed
      moves = moves and self._alone >= SURE_TIME - 1e-6
      nearer = finite and lead.dRel < self._distance
      about_there = slow and abs(lead.dRel - self._distance) <= NOISE_GAP
      # nearer also after a second of its own way: a car that cuts in, not one frame of a wrong speed (Codex 2026-12-26)
      at_once = about_there or (finite and lead.dRel + max(lead.vLead, 0.0) <= self._distance)
      in_place = finite and self._in_place(float(lead.dRel), float(lead.vLead))
      further = not (about_there or nearer)
      moves_up = moves and finite and lead.vLead < LEAVING_SPEED and self._distance <= LEAD_MAX_DISTANCE
      sure = self._sure("there" if about_there else "nearer" if nearer else "further" if in_place else
                        "moves" if moves_up else "away", elapsed)
      if sure and further and not moves and self._before is not None:  # the last radar point was a wrong one, nearer than the lead
        self._distance, self._before, self._placed, self._unseen = self._before, None, KNOWN_TIME, 0.0
        return False
      if in_place and self._camera is None:
        self._camera = float(lead.dRel)
      if in_place or moves_up or (slow and there):
        self._known += elapsed if learn else 0.0
        if in_place or moves_up or sure or nearer or about_there:  # what the planner does not take yet is no look at the lead
          self._unseen = 0.0
      elif sure:
        self._clear()
      if sure and nearer and slow:
        self._place(lead, elapsed)
        self._stays(SURE_TIME)
      elif about_there:
        self._stays(elapsed)
      return at_once or moves or (sure and not (further and in_place))
    if slow and (there or lead.radar):
      if not learn and (self._lead is None or not there):
        self._clear()
        return True
      self._known += elapsed if learn else 0.0
      self._unseen = 0.0
      self._sure(None, elapsed)
      self._place(lead, elapsed)
      self._measured, self._alone = bool(lead.radar), 0.0
      if lead.vLead > CREEP_SPEED:
        self._still = 0.0
      if not lead.radar:
        self._learn(float(lead.dRel), elapsed)
      elif model is not None:
        self._learn(model[0], elapsed)
    elif (lead.radar and not (there and finite and lead.vLead < LEAVING_SPEED)) or self._sure("leaves", elapsed):
      self._clear()
    return True

  def update(self, radar_state, *, allowed: bool, valid: bool, v_ego: float, model_lead, now: float, engaged: bool = True):
    """radar_state, or a copy with the lead that dropped out. valid: radar_state and v_ego are. model_lead: a valid modelV2's
    leadsV3[0], or None. now: planner clock. engaged: openpilot has the pedals; if not, the lead is only kept in mind."""
    elapsed = 0.0 if self._last is None else now - self._last
    self._last = now
    if not allowed or not math.isfinite(v_ego) or not 0.0 <= elapsed <= MAX_FRAME_GAP:
      self._moving, self._moved, self._seen = 0.0, 0.0, None
      self._clear()
      return radar_state
    self.active = False
    standing, way = abs(v_ego) < STANDING_SPEED, max(v_ego, 0.0) * elapsed
    self._distance = max(self._distance - way, MIN_DISTANCE)
    if self._camera is not None:
      self._camera = max(self._camera - way, MIN_DISTANCE)
    if self._before is not None:
      self._before = max(self._before - way, MIN_DISTANCE)
    self._still = self._still + elapsed if standing else 0.0
    self._way_off = 0.0 if engaged else self._way_off + way
    if self._way_off > SAME_GAP:
      self._clear()
    self._unseen += elapsed
    model = None
    if model_lead is not None and model_lead.prob >= MODEL_PROB and len(model_lead.v) and len(model_lead.x):
      model = float(model_lead.x[0]) - RADAR_TO_CAMERA, float(model_lead.v[0])
      if not all(map(math.isfinite, model)):
        model = None
    lead = radar_state.leadOne
    seen = model
    if seen is None and valid and lead.status and not lead.radar and math.isfinite(lead.dRel) and math.isfinite(lead.vLead):
      seen = float(lead.dRel), float(lead.vLead)  # radard takes it from the camera with less than MODEL_PROB as well
    if seen is None or seen[1] <= MOVE_SPEED or (self._seen is not None and abs(seen[0] - self._seen) > SAME_GAP):
      self._moving = self._moved = 0.0  # it stands, or it is another car
    else:
      self._moving += elapsed
      self._moved += seen[1] * elapsed
    self._seen = None if seen is None else seen[0]
    if self._moving >= SURE_TIME - 1e-6 and self._lead is not None:
      self._distance += self._moved
      if self._camera is not None:
        self._camera += self._moved
      if self._before is not None:
        self._before += self._moved
      self._moved = 0.0
    self._invalid = 0.0 if valid else self._invalid + elapsed
    if self._invalid > MAX_FRAME_GAP + 1e-6:
      self._clear()
      return radar_state
    if lead.status:
      if not valid:
        self._sure(None, elapsed)  # nothing goes on over it
        return radar_state
      if self._see(lead, model, engaged or standing, engaged, elapsed):
        return radar_state

    if self._lead is None or self._known < KNOWN_TIME - 1e-6 or abs(v_ego) > EGO_MAX_SPEED:
      self._clear()
      return radar_state
    against = None
    if model_lead is not None:
      if model_lead.prob < CLEAR_PROB:
        against = "clear"
      elif model is not None and (model[1] >= LEAVING_SPEED or model[0] >= self._distance + LEAVING_GAP):
        against = "away"
    if self._unseen >= HOLD_TIME - 1e-6 or (not lead.status and self._sure(against, elapsed)):
      self._clear()
      return radar_state
    if not engaged:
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
