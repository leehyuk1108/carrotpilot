"""No gas, and an early gentle slowing, behind a lead while the model already ends its path in a stop (Traverse, user
report 2026-12-26: "about to stop it lets go of the brake, drives on and then stops, on a straight road too, like 19:28").

The plan follows the lead alone. Before a red light the lead slowed from 40 to 33 km/h, sped up to 35 km/h for 2 s and
then braked to a stop: the plan went -0.60, +0.44 and -3.10 m/s^2 with the collision warning (0000035c 19:28:05). The model
asked for -0.4..-0.6 the whole time and ended its 10 s path standing. The same 19:26:18: -1.31, +0.32, -2.41.

While a lead is within MAX_LEAD_DISTANCE and the model asks to slow down and ends below BEGIN_END_SPEED for BEGIN_TIME, the
target is at most the model's own acceleration, but never below MIN_ACCEL because of this; under BRAKE_SPEED it only keeps
the gas away, so that the car still rolls up to the lead. The plan's own braking always goes through. The planner takes the
speed target down with it: LongControl adds a speed error to the plan, which made gas of a plan of -0.05 (Codex 2026-12-26).
It lasts until the model no longer sees the stop, the lead is gone, or the car nearly stands.

In the 55 min behind a lead with openpilot driving in the logs of 2026-12-23..26 it would have acted 8 times, each time
before a real stop or a slowing to less than 60 % of the speed."""
import math

BEGIN_SPEED = 2.0  # m/s, at the first sight of the stop
MAX_SPEED = 80 / 3.6  # m/s
END_SPEED = 1.5  # m/s, nearly standing: the plan and LeadStopEarly make the stop
BRAKE_SPEED = 15 / 3.6  # m/s, below it: no gas, but no brake from here either
MAX_LEAD_DISTANCE = 50.0  # m, as the signal stop prepare: it works without a lead nearer than this
BEGIN_ACCEL = -0.3  # m/s^2, the model's
BEGIN_END_SPEED = 1.5  # m/s, the end of the model's path
BEGIN_TIME = 0.3  # s
HOLD_ACCEL = -0.15  # m/s^2
HOLD_END_SPEED = 3.0  # m/s
LOST_TIME = 0.3  # s without the stop, the lead or a valid message, before it ends
MAX_FRAME_GAP = 0.2  # s
MIN_ACCEL = -0.6  # m/s^2
GAS_OFF_JERK = 3.0  # m/s^3: the gas goes faster than the cap's brake comes
SPEED_MARGIN = 0.03  # m/s the speed target stays below the car's speed of the next two plans


def lead_model_stop_supported(CP) -> bool:
  return str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE" and bool(CP.openpilotLongitudinalControl)


class LeadModelStop:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.active = False
    self._seen = 0.0  # s of the stop, before it is active
    self._missing = 0.0  # s without it
    self._last = None  # planner time of the last frame
    self._need = 0.0

  def update(self, *, allowed: bool, v_ego: float, lead, model_accel: float, model_end_speed: float, now: float) -> float | None:
    """The most the plan may ask for (m/s^2, 0 or less), or None. lead: None while nothing is known, as without a valid
    radarState and modelV2."""
    if not allowed or not all(math.isfinite(v) for v in (v_ego, model_accel, model_end_speed, now)):
      self.reset()
      return None
    elapsed = 0.0 if self._last is None else now - self._last
    if not 0.0 <= elapsed <= MAX_FRAME_GAP:
      self.reset()
      elapsed = 0.0
    self._last = now

    near = bool(lead is not None and lead.status and math.isfinite(lead.dRel) and lead.dRel <= MAX_LEAD_DISTANCE)
    if not self.active:
      begin_speed = END_SPEED if self._seen > 0.0 else BEGIN_SPEED
      if near and begin_speed <= v_ego <= MAX_SPEED and model_accel <= BEGIN_ACCEL and model_end_speed <= BEGIN_END_SPEED:
        self._seen += elapsed
        self._missing = 0.0
      elif lead is None and self._missing + elapsed < LOST_TIME - 1e-6:
        self._missing += elapsed  # it neither goes on nor begins anew (Codex 2026-12-26: below BEGIN_SPEED it could not)
      else:
        self._seen = self._missing = 0.0
      if self._seen < BEGIN_TIME - 1e-6:
        return None
      self.active = True
      self._missing = 0.0
    elif near and model_accel <= HOLD_ACCEL and model_end_speed <= HOLD_END_SPEED:
      self._missing = 0.0
    else:
      self._missing += elapsed
    if v_ego < END_SPEED or v_ego > MAX_SPEED or self._missing >= LOST_TIME - 1e-6:
      last = self._last
      self.reset()
      self._last = last
      return None
    if self._missing == 0.0:  # a frame without the stop keeps the last target
      self._need = min(max(model_accel, MIN_ACCEL), 0.0)
    return self._need if v_ego >= BRAKE_SPEED else 0.0
