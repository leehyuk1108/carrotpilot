"""GM engine cars: a start from a stop lets go of the brake first and rolls on the engine's own creep; the gas comes only once
the car rolls and the lead is really leaving (user request 2026-12-25: "brake first, then the car rolls, then the gas";
in stop-and-go traffic a lead that moved a few metres got the gas each time, which made the passengers sick).

What the brake alone does was in the user's own log, Traverse 0000034e 14:21:54 and 14:25:54 (2026-12-25): two starts whose
gas the ECM ignored. The wheels turned 1.0 s after the brake left and the car made 1.3, 2.7, 4.3 and 5.2 km/h at 1.5, 3, 5
and 8 s, on 0.25-0.45 m/s^2 at first. In 17 starts of 2026-12-23 and 12-25 a lead that drove off passed 9 km/h 1.0-2.0 s
after our brake left, so its gas comes about when the car has begun to roll. Those leads replayed against a simple car
model: gas 1.3-1.9 s after the brake, 5-9 km/h at 3 s; queue hops of up to 6 m (0.7 m/s^2) need no gas at all.

A start (begin() to STARTED_SPEED) goes through limit(), which holds LongControl's request:
- a braking request passes as it is, and a real brake begins the start again
- the gas is closed, so no gas and no brake, until the car rolls and the road is open. A plan that asks for nothing, or a
  lead that is close and slow again, closes it
- open, the gas rises from RAMP_START at RAMP_RATE instead of the start's fixed step; the plan and CP.startAccel still decide
  below that

The gas does not wait when the brake leaves uphill (the engine's creep carries about 3 %). A car that does not roll gets it
also when the slope shows later, when the wheels turn backwards or once the plan has asked for NO_ROLL_TIME; a car that rolls
has its creep. The lead is followed all the time (observe), so a lead lost while the start begins is no clear road. Electric
cars have no creep of their own and are never held back (user, same day)."""
import math

from opendbc.car.gm.values import is_engine_car_long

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
STARTED_SPEED = 0.6  # m/s: pid drives (CP.vEgoStarting is less), and
OPEN_TIME = 1.0  # s of open gas behind it: the start is over
CATCH_TIME = 0.8  # s of the gas from standing wheels to ROLLING_SPEED after a roll back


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
    self.rolled_back = False  # and nothing has stopped it since
    self._caught = 0.0  # s since the wheels turned back last
    self.reset()

  def reset(self) -> None:
    self.active = False  # a start from a stop is under way
    self._braking = False  # its brake has not left yet
    self._slow = 0.0  # s the plan asked for gas without the car rolling
    self._close()

  def begin(self) -> None:
    """A start from a stop begins in this frame."""
    self.reset()
    self.active = self._braking = True

  def _close(self) -> None:
    self.gas_open = False
    self._keep_open = False  # the creep did not do: a near lead does not close the gas, only the plan does
    self._gas = self._open_time = 0.0

  def observe(self, v_wheels: float, lead) -> None:
    """Every control frame, stopped and disengaged ones too. v_wheels: vEgoRaw; the filtered vEgo swings to -0.12 m/s after a
    firm stop (Codex 2026-12-25 Q2). A roll back is over once the wheels no longer turn back, so a stop that ends while they
    do has not forgotten it (U1). Only the gas that catches the car goes on from there until it rolls forward: a car that
    stands without that gas, or for CATCH_TIME with it, is not held by it (V1)."""
    self._no_lead = 0.0 if lead.status else self._no_lead + self._dt
    self._leaving = self._leaving + self._dt if lead.status and lead_calls_for_gas(lead) else 0.0
    self._caught = 0.0 if v_wheels < 0.0 else self._caught + self._dt
    catching = v_wheels < 0.0 or (self.gas_open and v_wheels < ROLLING_SPEED and self._caught < CATCH_TIME)
    self.rolled_back = v_wheels <= ROLL_BACK_SPEED or (self.rolled_back and catching)

  def wants_gas(self, plan_accel: float, pitch: float) -> bool:
    """The plan asks to go, or it does not brake and the car would roll back, or does. Not for a plan that wants the stop."""
    return asks_to_go(plan_accel) or (plan_accel >= 0.0 and (is_uphill(pitch) or self.rolled_back))

  def limit(self, request: float, go: bool, v_ego: float, lead, pitch: float) -> float:
    """go: wants_gas(), and the plan does not ask for the stop."""
    if not self.active:
      return request
    if request < BRAKE_REQUEST:
      self.begin()
      return request
    brake_leaves, self._braking = self._braking, False
    rolling = v_ego >= ROLLING_SPEED
    if rolling:
      self._slow = 0.0  # whatever the plan asks meanwhile
    if request <= 0.0 or not go:
      self._close()  # pid adds a speed error to its plan: no gas for that either
      return min(request, 0.0)
    if brake_leaves and not rolling and is_uphill(pitch) and request > RAMP_START:
      self.gas_open = True
      self._gas = request
      return request

    if not rolling:
      self._slow += self._dt
    was_open = self.gas_open
    cannot_creep = not rolling and (is_uphill(pitch) or self.rolled_back or self._slow >= NO_ROLL_TIME - 1e-6)
    road_open = self._leaving >= CONFIRM_TIME - 1e-6 or self._no_lead >= NO_LEAD_CONFIRM_TIME - 1e-6
    if cannot_creep:
      self._keep_open = True
    if cannot_creep or (rolling and road_open):
      self.gas_open = True
    elif lead_is_near(lead) and not self._keep_open:
      self._close()
    if not self.gas_open:
      return 0.0
    self._open_time += self._dt
    ceiling = self._gas + RAMP_RATE * self._dt
    if not was_open or self.rolled_back:
      ceiling = max(ceiling, RAMP_START)
    self._gas = min(request, ceiling)
    if self._gas >= request and self._open_time >= OPEN_TIME and v_ego >= STARTED_SPEED:
      self.reset()
      return request
    return self._gas


def creep_start_supported(CP) -> bool:
  return is_engine_car_long(CP)
