"""Optional Hyundai CAN-FD observations, with explicit length and freshness."""

import math
from typing import NamedTuple


# Shared input contract for the existing optional EV4 stop handoff in stopping.py.
EV4_STOP_MAX_AGE_NS = 60_000_000


class Ev4StopMotion(NamedTuple):
  wheel_stamp: int
  reversing: bool
  stationary: bool
  forward: bool = False


def fresh_values(parser, name, address, size, now, max_age_ns=150_000_000):
  if parser is None or parser.bus_timeout or len(parser.dat.get(address, b"")) != size:
    return None
  stamp = max(parser.ts_nanos.get(name, {}).values(), default=0)
  if stamp <= 0 or not 0 <= now - stamp <= max_age_ns:
    return None
  return parser.vl.get(name)


def front_bsd(parser, now):
  name = "BLINDSPOTS_FRONT_CORNER_1"
  if parser is None or name not in parser.vl:
    return None  # This optional channel has not been admitted.
  values = fresh_values(parser, name, 0x1E5, 16, now)
  if values is None:
    return True, True  # Loss of an admitted channel is not evidence of clearance.
  return tuple(values.get(field) != 0 for field in ("INDICATOR_LEFT", "INDICATOR_RIGHT"))


class SteeringRateSign:
  def __init__(self):
    self.angle = None
    self.stamp = 0
    self.sign = 0

  def update(self, parser, now):
    values = fresh_values(parser, "STEERING_SENSORS", 0x125, 16, now)
    if values is None:
      self.angle, self.stamp, self.sign = None, 0, 0
      return 0.0
    stamp = max(parser.ts_nanos["STEERING_SENSORS"].values())
    angle = -values["STEERING_ANGLE"]
    if stamp > self.stamp:
      if self.angle is not None and stamp - self.stamp <= 150_000_000:
        delta = angle - self.angle
        if abs(delta) > 1e-3:
          self.sign = math.copysign(1.0, delta)
      else:
        self.sign = 0
      self.angle, self.stamp = angle, stamp
    return values["STEERING_RATE"] * self.sign


def ev4_lane_position(camera, now):
  values = fresh_values(camera, "ADRV_0x1ea", 0x1EA, 32, now)
  if values is not None:
    # The shared DBC calls byte 15 SET_ME_FF. On EV4 its nibbles vary independently.
    packed = int(values["SET_ME_FF"])
    lane, count = packed >> 4, packed & 0xF
    if 1 <= lane <= count < 15:
      return lane, count
  return 0, 0


def ev4_mainline_lane_count(parser, now):
  # The position message describes the current road. A 0x099 SEGMENT can describe a future link.
  link = fresh_values(parser, "CANFD_HDA_INFO_364", 0x364, 16, now, max_age_ns=450_000_000)
  if link is None or link.get("LinkClass") != 1:
    return 0
  position = fresh_values(parser, "CANFD_NAVI_POSITION_363", 0x363, 16, now, max_age_ns=450_000_000)
  count = int(position.get("MAP_LANE_COUNT", 0)) if position is not None else 0
  # These counts recur on multiple current-link snapshots. Ignore other encodings for control.
  return count if 1 <= count <= 5 else 0
