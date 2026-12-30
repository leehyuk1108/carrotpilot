"""Dampen small-radius model requests only on a confirmed straight queue approach."""
import math


MAX_SPEED = 8.0 / 3.6
FULL_SPEED = 4.0 / 3.6
CONFIRM_NS = 200_000_000
RAMP_NS = 300_000_000
RELEASE_NS = 800_000_000
MAX_AGE_NS = 150_000_000
STRAIGHT_BAND = 0.002  # 1/m. Preserve ordinary tracking and the requested direction.


def straight_lanes(lanes, now_ns: int) -> bool:
  stamp = lanes.receivedMonoTime
  if not (stamp and 0 <= now_ns - stamp <= MAX_AGE_NS and lanes.leftValid and lanes.rightValid
          and lanes.leftShapeValid and lanes.rightShapeValid):
    return False
  left, right = lanes.leftPositionM, lanes.rightPositionM
  return (left < 0.0 < right and 2.6 <= right - left <= 4.2 and abs(left + right) <= 0.5
          and abs(lanes.leftHeadingRad) <= 0.018 and abs(lanes.rightHeadingRad) <= 0.018
          and abs(lanes.leftCurvatureInvM) <= 0.002 and abs(lanes.rightCurvatureInvM) <= 0.002)


def approaching_stop(sm, now_ns: int) -> bool:
  for name in ('carState', 'modelV2', 'radarState'):
    if not (sm.valid[name] and sm.alive[name] and 0 <= now_ns - sm.logMonoTime[name] <= MAX_AGE_NS):
      return False
  cs, model, lead = sm['carState'], sm['modelV2'], sm['radarState'].leadOne
  if not (cs.canValid and cs.gearShifter == 'drive' and not cs.standstill
          and not cs.gasPressed and not cs.blinkerLever and not model.meta.autoLaneChange.raw
          and -8.0 < cs.aEgo < -0.12 and abs(cs.yawRate) < 0.02 and abs(cs.steeringAngleDeg) < 30.0
          and abs(cs.steeringRateDeg) < 50.0):
    return False
  if not (lead.status and 1.0 < lead.dRel < 10.0 and abs(lead.yRel) < 0.7 and abs(lead.vLead) < 1.0):
    return False
  # The 33-point plan samples ~1.9 and ~3.2 seconds ahead. shouldStop alone often arrives too late.
  speed, path = model.velocity.x, model.position.y
  return (len(speed) == 33 and len(path) == 33 and abs(speed[14]) < 1.0 and abs(speed[18]) < 0.6
          and abs(path[18]) < 0.15 and abs(path[24]) < 0.20 and straight_lanes(cs.stockLaneGeometry, now_ns))


class StraightStopDamping:
  def __init__(self):
    self.reset()

  def reset(self):
    self.start_ns = self.last_ns = self.release_ns = 0
    self.weight = 0.0

  def update(self, sm, now_ns: int, target: float) -> float:
    """Called before the normal curvature filter, never on lane changes or clamp corrections."""
    cs = sm['carState']
    speed = cs.vEgo
    if not (0.0 < speed < MAX_SPEED and abs(target) < 0.020 and approaching_stop(sm, now_ns)):
      self.reset()
      return target
    if not 0 < now_ns - self.last_ns <= 50_000_000:
      self.reset()
    if not self.start_ns:
      # Do not start mid-turn or during a crawl away from a previous stop.
      if cs.steeringPressed or speed < FULL_SPEED or abs(cs.steeringAngleDeg) > 8.0:
        return target
      self.start_ns = now_ns
    self.last_ns = now_ns
    elapsed = now_ns - self.start_ns
    # Never reapply the full bend in a single tick when the driver takes over.
    # Only fade while ALL independent straight-stop checks still pass. Driver
    # override, actuator authority and steering limits stay with the car controller.
    if cs.steeringPressed and not self.release_ns:
      self.release_ns = now_ns
    if self.release_ns:
      if self.weight == 0.0 or now_ns - self.release_ns >= RELEASE_NS:
        self.reset()
        return target
      weight = self.weight * (1.0 - (now_ns - self.release_ns) / RELEASE_NS)
    else:
      weight = self.weight = min(1.0, max(0.0, (elapsed - CONFIRM_NS) / RAMP_NS))
    if weight == 0.0 or abs(target) <= STRAIGHT_BAND:
      return target
    # Ease in. Give back the full model request as it becomes a substantial turn.
    weight = min(weight, (MAX_SPEED - speed) / (MAX_SPEED - FULL_SPEED),
                 (0.020 - abs(target)) / 0.005)
    excess = abs(target) - STRAIGHT_BAND
    return target - math.copysign(0.9 * weight * excess, target)
