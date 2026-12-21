"""openpilot 1.0 Autospeed shaping of the model's acceleration (commaai 21f7747d3, 8ca7fef60).

Used only in blended (experimental) mode with ExperimentalAutospeed on. The planner still takes the smaller of the
MPC's (leads, cruise) and the model's acceleration, so neither part can accelerate past what the MPC allows:
- CurveSpeed eases the model's acceleration by up to 0.5 m/s^2 when the planned path reaches 2.8 m/s^2 of lateral
  acceleration within 6 s;
- AccelBoost adds a little gas on the standard and aggressive personalities while the plan shows a clear road ahead.
"""
import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL

AUTOSPEED_PARAM = "ExperimentalAutospeed"

MAX_LAT_ACCEL = 2.8
MAX_ACCEL_OFFSET = 0.5
MAX_OFFSET_JERK = 0.5
LOOKAHEAD_TIME = 6.0

PLAN_GATE = [-0.5, 1.0]  # m/s the plan runs ahead of holding the current speed: no boost at 0.5 behind, full boost at 1 ahead


class CurveSpeed:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.accel_offset = 0.0

  def reset(self):
    self.accel_offset = 0.0

  def update(self, model, roll):
    target = 0.0
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= MAX_LAT_ACCEL:
        target = -MAX_ACCEL_OFFSET
        break
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    return self.accel_offset


def get_accel_boost(personality=log.LongitudinalPersonality.standard):
  # extra accel on top of the model's in m/s^2, and the extra fraction of the model's accel when speeding up
  if personality in (log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.moreRelaxed):
    return 0.0, 0.0
  elif personality == log.LongitudinalPersonality.standard:
    return 0.15, 0.1
  elif personality == log.LongitudinalPersonality.aggressive:
    return 0.3, 0.2
  raise NotImplementedError("Longitudinal personality not supported")


class AccelBoost:
  def __init__(self, dt=DT_MDL):
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)  # smooths 1-3 frame blips in the plan
    self.bias_filter = FirstOrderFilter(0.0, 1.0, dt)  # the bias drops at once when the plan slows and comes back over ~1 s

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.0

  def update(self, personality, model, v_ego, output_a_target_e2e, curve_offset):
    bias, gain = get_accel_boost(personality)
    pos = model.position
    # m/s the plan's average speed over the next 10 s (distance / time) runs ahead of the current speed
    plan_ahead = pos.x[-1] / pos.t[-1] - max(v_ego, 1.0) if len(pos.x) and len(pos.t) == len(pos.x) and pos.t[-1] > 0 \
      else PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    # clear road ahead, none while slowing for a curve
    gate = float(np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0])) if curve_offset == 0.0 else 0.0
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)  # drop at once when a slowdown shows up in the plan
    self.bias_filter.update(bias * gate)  # come back slowly once it clears

    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)  # boost gas only while the road ahead is clear, braking is left to the model
    return output_a_target_e2e + gas_boost + self.bias_filter.x


class Autospeed:
  def __init__(self, dt=DT_MDL):
    self.curve_speed = CurveSpeed(dt)
    self.accel_boost = AccelBoost(dt)

  def reset(self):
    self.curve_speed.reset()
    self.accel_boost.reset()

  def update(self, model, roll, personality, v_ego, a_target_e2e):
    curve_offset = self.curve_speed.update(model, roll)
    return self.accel_boost.update(personality, model, v_ego, a_target_e2e + curve_offset, curve_offset)
