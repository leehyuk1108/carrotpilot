"""Receive-only Traverse hazard lights, for display (Navdy turn-signal arrows).

BCM 0x140 (BCMTurnSignals, bus 0, 1 Hz and on change) byte2 bit7 is the hazard switch: set in 420 of the 422 s with
both lamps lit and in none of the 481 s with one lamp lit (TRAVERSE_CAN_MAP.md 0x140, confirmed). During hazards the
DBC TurnSignals field (byte2 bits3-2) stays 0, so carState.leftBlinker/rightBlinker are both false and the Navdy
showed nothing. The Malibu's 0x140 is three bytes without this bit (its hazards are only on bus1 0x106), so this is
the Traverse only. Never used for control: carState.leftBlinker/rightBlinker are unchanged.

The same frame's byte0 bit6 is the brake lamp (TRAVERSE_CAN_MAP.md 0x140, confirmed). Under openpilot longitudinal it
follows how hard the friction brake is applied, not the 0x214 brake-execute bit: 1-9 counts lit it 15% of the time,
30-49 counts 72% and 50 and up 95% (2026-12-04 eco/lamp_a1.py, 134 segments). The Navdy deceleration dot uses it to
tell a deceleration the cars behind cannot see (orange) from one they can (red). Display only.

Byte0 also carries the lamps the cluster's own car shows (TRAVERSE_CAN_MAP.md 0x140): bit1 tail/parking lamps
(likely; agrees with bus1 0x310), bit4 low beam (likely: night 99.5 %, the day only in rain and tunnels) and bit7 high
beam (confirmed). Display only.
"""

HAZARD_ADDRESS = 0x140
HAZARD_BUS = 0
HAZARD_MAX_AGE_NS = 3_000_000_000  # 1 Hz frame plus every change; tolerate a missed frame


def decode_hazard(data: bytes) -> bool | None:
  return bool(data[2] & 0x80) if len(data) >= 3 else None


def decode_brake_lights(data: bytes) -> bool | None:
  return bool(data[0] & 0x40) if len(data) >= 3 else None


def decode_exterior_lamps(data: bytes) -> tuple[bool, bool, bool] | None:
  """(tail/parking lamps, low beam, high beam)."""
  return (bool(data[0] & 0x02), bool(data[0] & 0x10), bool(data[0] & 0x80)) if len(data) >= 3 else None


class TraverseHazardLights:
  def __init__(self):
    self.sample_ns = -1
    self.on = False
    self.brake = False
    self.brake_lights: bool | None = None  # the last update's brake lamp, None while the frame is missing or stale
    self.lamps = (False, False, False)
    self.exterior_lamps: tuple[bool, bool, bool] | None = None  # likewise: (tail/parking, low beam, high beam)

  def update(self, can_packets, now_ns: int) -> bool | None:
    for sample_ns, frames in can_packets:
      if not self.sample_ns <= sample_ns <= now_ns or now_ns - sample_ns > HAZARD_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if address == HAZARD_ADDRESS and bus == HAZARD_BUS:
          value = decode_hazard(data)
          if value is not None:
            self.on = value
            self.brake = bool(decode_brake_lights(data))
            self.lamps = decode_exterior_lamps(data) or (False, False, False)
            self.sample_ns = sample_ns
    if self.sample_ns >= 0 and 0 <= now_ns - self.sample_ns <= HAZARD_MAX_AGE_NS:
      self.brake_lights = self.brake
      self.exterior_lamps = self.lamps
      return self.on
    self.brake_lights = None
    self.exterior_lamps = None
    return None
