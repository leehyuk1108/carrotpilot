"""GM engine cars: a start from a stop lets go of the brake first and rolls on the engine's own creep; the gas comes only once
the car rolls and the lead is really leaving (user request 2026-12-25: "brake first, then the car rolls, then the gas";
in stop-and-go traffic a lead that moved a few metres got the gas each time, which made the passengers sick).

What the brake alone does was in the user's own log, Traverse 0000034e 14:21:54 and 14:25:54 (2026-12-25): two starts whose
gas the ECM ignored. The wheels turned 1.0 s after the brake left and the car made 1.3, 2.7, 4.3 and 5.2 km/h at 1.5, 3, 5
and 8 s, on 0.25-0.45 m/s^2 at first. In 17 starts of 2026-12-23 and 12-25 a lead that drove off passed 9 km/h 1.0-2.0 s
after our brake left, so its gas comes about when the car has begun to roll. Those leads replayed against a simple car model: gas
1.3-1.9 s after the brake, 8-9 km/h at 3 s (the log's own starts 8.5-11) and a third less jerk; queue hops of up to 6 m
(0.7 m/s^2) need no gas at all.

limit() holds LongControl's request under a ceiling, a braking request passes as it is:
- creep: 0, so no gas and no brake
- ramp: from RAMP_START up at RAMP_RATE, so the gas comes in smoothly instead of the start's fixed step; the plan and
  CP.startAccel still decide below it

The creep is skipped uphill (the engine's creep carries about 3 %), and given up when the wheels have not turned
NO_ROLL_TIME after the brake left or the car rolls back. Electric cars have no creep of their own and are never held back (user, same day)."""
import math

from opendbc.car.gm.values import is_engine_acc_long

CREEP_REQUEST = 0.0  # m/s^2
ROLLING_SPEED = 0.15  # m/s, the car rolls: the gas may follow
MOVING_SPEED = 0.05  # m/s, the wheels turn at all
ROLL_BACK_SPEED = -0.1  # m/s
NO_ROLL_TIME = 1.5  # s without the brake and the wheels still stand: the creep is not enough here
CREEP_MAX_SPEED = 2.5  # m/s: faster than any creep, the road runs down; the plan alone from here
UPHILL_PITCH = 0.01  # rad; the device read about 0.013 too low on that drive
LEAD_LEAVING_SPEED = 2.5  # m/s
LEAD_GAP = 10.0  # m: this far away and moving, creeping does not keep up
LEAD_GAP_SPEED = 1.0  # m/s
FAR_GAP = 15.0  # m: not a car to creep up to
CONFIRM_TIME = 0.2  # s of a lead that calls for the gas
NO_LEAD_CONFIRM_TIME = 0.5  # s without the lead that was there when the brake left: a dropout is not a clear road
RAMP_START = 0.5  # m/s^2, a little over what the creep itself makes
RAMP_RATE = 1.5  # m/s^3


def lead_calls_for_gas(lead) -> bool:
  return bool(lead.vLead >= LEAD_LEAVING_SPEED or lead.dRel >= FAR_GAP or
              (lead.dRel >= LEAD_GAP and lead.vLead >= LEAD_GAP_SPEED))


class CreepStart:
  def __init__(self, dt: float):
    self._dt = float(dt)
    self.reset()

  def reset(self) -> None:
    self.phase = None  # None, 'creep' or 'ramp'
    self._time = self._confirm = self._no_lead = 0.0
    self._had_lead = False
    self._ceiling = 0.0

  def begin(self, pitch: float) -> None:
    """A start from a stop begins in this frame."""
    self.reset()
    if not (math.isfinite(pitch) and pitch > UPHILL_PITCH):
      self.phase = 'creep'

  def limit(self, request: float, v_ego: float, lead, accel_max: float) -> float:
    if self.phase == 'creep':
      # a start can still wait on the brake for its plan (longcontrol.py START_PLAN_MIN_ACCEL): only time without it counts
      self._time = self._time + self._dt if request >= 0.0 else 0.0
      if lead.status:
        self._had_lead = True
        self._no_lead = 0.0
        self._confirm = self._confirm + self._dt if lead_calls_for_gas(lead) else 0.0
        wanted = self._confirm >= CONFIRM_TIME - 1e-6
      else:
        self._confirm = 0.0
        self._no_lead += self._dt
        wanted = not self._had_lead or self._no_lead >= NO_LEAD_CONFIRM_TIME - 1e-6
      rolling = v_ego >= ROLLING_SPEED
      if v_ego <= ROLL_BACK_SPEED or v_ego >= CREEP_MAX_SPEED or (rolling and wanted) or \
         (v_ego < MOVING_SPEED and self._time >= NO_ROLL_TIME - 1e-6):
        self.phase = 'ramp'
        self._ceiling = RAMP_START
      else:
        self._ceiling = CREEP_REQUEST
      return min(request, self._ceiling)
    if self.phase == 'ramp':
      self._ceiling += RAMP_RATE * self._dt
      if self._ceiling < accel_max:
        return min(request, self._ceiling)
      self.reset()
    return request


def creep_start_supported(CP) -> bool:
  return is_engine_acc_long(CP)
