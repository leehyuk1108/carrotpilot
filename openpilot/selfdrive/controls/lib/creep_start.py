"""GM engine cars: a start from a stop lets go of the brake first and rolls on the engine's own creep; the gas comes only once
the car rolls and the lead is really leaving (user request 2026-12-25: "brake first, then the car rolls, then the gas";
in stop-and-go traffic a lead that moved a few metres got the gas each time, which made the passengers sick).

What the brake alone does was in the user's own log, Traverse 0000034e 14:21:54 and 14:25:54 (2026-12-25): two starts whose
gas the ECM ignored. The wheels turned 1.0 s after the brake left and the car made 1.3, 2.7, 4.3 and 5.2 km/h at 1.5, 3, 5
and 8 s, on 0.25-0.45 m/s^2 at first. In 17 starts of 2026-12-23 and 12-25 a lead that drove off passed 9 km/h 1.0-2.0 s
after our brake left, so its gas comes about when the car has begun to roll. Those leads replayed against a simple car
model: gas 1.3-1.9 s after the brake, 8-9 km/h at 3 s (the log's own starts 8.5-11) and a third less jerk; queue hops of up
to 6 m (0.7 m/s^2) need no gas at all.

limit() holds LongControl's request under a ceiling, a braking request passes as it is:
- brake: the start has begun but the plan still brakes or does not ask to go; the creep begins when it does, also after a
  brake in between
- creep: 0, so no gas and no brake
- ramp: from RAMP_START up at RAMP_RATE, so the gas comes in smoothly instead of the start's fixed step; the plan and
  CP.startAccel still decide below it. A lead that is close and slow again, or a plan that asks for nothing, closes it

The creep is skipped when the brake leaves uphill (the engine's creep carries about 3 %), and given up when the slope shows
later, when the car rolls back or once the plan has asked for NO_ROLL_TIME without the car rolling. The lead is followed all
the time (observe), so a lead lost while the start begins is no clear road. Electric cars have no creep of their own and are
never held back (user, same day)."""
import math

from opendbc.car.gm.values import is_engine_car_long

CREEP_REQUEST = 0.0  # m/s^2
ROLLING_SPEED = 0.15  # m/s, the car rolls: the gas may follow
ROLL_BACK_SPEED = -0.1  # m/s
PLAN_MIN_ACCEL = 0.1  # m/s^2: the plan asks to go above this. In 20 starts of those days it did from its first frame on
BRAKE_REQUEST = -0.05 - 1e-6  # m/s^2: a brake below it begins the creep again, a passing -0.01 does not
NO_ROLL_TIME = 1.8  # s without the brake and without rolling (the logs' creep rolls after 1.2 s): the creep is not enough
UPHILL_PITCH = 0.01  # rad; the device read about 0.013 too low on that drive
LEAD_LEAVING_SPEED = 2.5  # m/s
LEAD_GAP = 10.0  # m: this far away and moving, creeping does not keep up
LEAD_GAP_SPEED = 1.0  # m/s
FAR_GAP = 15.0  # m: not a car to creep up to
LEAD_SLOW_SPEED = 2.0  # m/s: slower than this and nearer than LEAD_GAP, the lead has not left after all
CONFIRM_TIME = 0.2  # s of a lead that calls for the gas
NO_LEAD_CONFIRM_TIME = 0.5  # s without a lead: a dropout is not a clear road
RAMP_START = 0.5  # m/s^2, a little over what the creep itself makes
RAMP_RATE = 1.5  # m/s^3
STARTED_SPEED = 0.6  # m/s: pid drives (CP.vEgoStarting is less); a start slower than this keeps its ceiling


def lead_calls_for_gas(lead) -> bool:
  return bool(lead.vLead >= LEAD_LEAVING_SPEED or lead.dRel >= FAR_GAP or
              (lead.dRel >= LEAD_GAP and lead.vLead >= LEAD_GAP_SPEED))


def lead_is_near(lead) -> bool:
  return bool(lead.status and lead.dRel < LEAD_GAP and lead.vLead < LEAD_SLOW_SPEED)


def asks_to_go(plan_accel: float) -> bool:
  return plan_accel > PLAN_MIN_ACCEL + 1e-6  # the plan is a Float32: its 0.1 is a little more than 0.1


def is_uphill(pitch: float) -> bool:
  return math.isfinite(pitch) and pitch > UPHILL_PITCH


class CreepStart:
  def __init__(self, dt: float):
    self._dt = float(dt)
    self._leaving = self._no_lead = 0.0
    self.rolled_back = False  # and has not rolled forward since
    self.reset()

  def reset(self) -> None:
    self.phase = None  # None, 'brake', 'creep' or 'ramp'
    self._slow = self._ceiling = 0.0
    self._creep_failed = False

  def begin(self) -> None:
    """A start from a stop begins in this frame."""
    self.reset()
    self.phase = 'brake'

  def observe(self, v_ego: float, lead, starting: bool) -> None:
    """Every control frame, stopped and disengaged ones too. starting: LongControl was starting or in pid until now."""
    self._no_lead = 0.0 if lead.status else self._no_lead + self._dt
    self._leaving = self._leaving + self._dt if lead.status and lead_calls_for_gas(lead) else 0.0
    self.rolled_back = v_ego <= ROLL_BACK_SPEED or (self.rolled_back and starting and v_ego < ROLLING_SPEED)

  def wants_gas(self, plan_accel: float, pitch: float) -> bool:
    """The plan asks to go, or it does not brake and the car would roll back, or does."""
    return asks_to_go(plan_accel) or (plan_accel >= 0.0 and (is_uphill(pitch) or self.rolled_back))

  def limit(self, request: float, plan_accel: float, v_ego: float, lead, accel_max: float, pitch: float) -> float:
    if self.phase is None:
      return request
    if request < BRAKE_REQUEST:
      self.begin()
      return request
    if v_ego >= ROLLING_SPEED:
      self._slow = 0.0  # it rolls, whatever the plan asks meanwhile
    if request <= CREEP_REQUEST or not self.wants_gas(plan_accel, pitch):
      # pid adds a speed error to its plan: no gas for that either. What comes after it starts at RAMP_START again
      if self.phase == 'ramp':
        self.phase = 'creep'
        self._slow = NO_ROLL_TIME if self._creep_failed and v_ego < ROLLING_SPEED else 0.0  # no second wait
      return min(request, CREEP_REQUEST)
    if self.phase == 'brake':
      if is_uphill(pitch):
        self.phase = 'ramp'
        self._ceiling = accel_max
        self._creep_failed = True
        return request
      self.phase = 'creep'
    if self.phase == 'ramp' and not self._creep_failed and lead_is_near(lead):
      self.phase = 'creep'
    if self.phase == 'creep':
      if v_ego < ROLLING_SPEED:
        self._slow += self._dt
      self._creep_failed = is_uphill(pitch) or self.rolled_back or self._slow >= NO_ROLL_TIME - 1e-6
      road_open = self._leaving >= CONFIRM_TIME - 1e-6 or self._no_lead >= NO_LEAD_CONFIRM_TIME - 1e-6
      if not self._creep_failed and not (v_ego >= ROLLING_SPEED and road_open):
        return CREEP_REQUEST
      self.phase = 'ramp'
      self._ceiling = RAMP_START
      return min(request, self._ceiling)
    self._ceiling = min(self._ceiling + RAMP_RATE * self._dt, accel_max)
    if self._ceiling >= accel_max and v_ego >= STARTED_SPEED:
      self.reset()
      return request
    return min(request, self._ceiling)


def creep_start_supported(CP) -> bool:
  return is_engine_car_long(CP)
