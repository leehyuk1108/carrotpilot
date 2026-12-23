"""Receive-only outside air temperature for display (Traverse, Malibu, Elantra).

ECM 0x3FC byte4 is the filtered value the cluster shows (raw * 0.5 - 40 C): it can
fall at any time but only rises while moving. byte7 mirrors byte4 on every observed
frame, and the radar-bus 0x303 outside-air value matched it on 8576/8596 frames.
The Malibu (CHEVROLET_MALIBU_ASCM) sends the same frame at 4 Hz on bus0; byte4 == byte7 on
all its logged frames (MALIBU_CAN_MAP.md 5.5), so TraverseOutsideAirTemp serves both cars.
Hyundai Elantra AD: the climate control's DATC11 0x044 byte3 (raw * 0.5 - 41 C, 1 Hz on bus0), equal to its
FATC11 0x383 byte3 on all 24 logged segments; a car with manual air conditioning may not send it.
"""

TRAVERSE_OAT_ADDRESS = 0x3FC
TRAVERSE_OAT_BUS = 0
OAT_MAX_AGE_NS = 2_000_000_000  # 4 Hz message; tolerate a few missed frames
OAT_MIN_C = -40.0
OAT_MAX_C = 85.0


def decode_outside_air_temp(data: bytes) -> float | None:
  if len(data) != 8 or data[4] != data[7]:
    return None
  celsius = data[4] * 0.5 - 40.0
  return celsius if OAT_MIN_C <= celsius <= OAT_MAX_C else None


def decode_elantra_outside_air_temp(data: bytes) -> float | None:
  if len(data) != 8 or data[3] in (0x00, 0xFF):
    return None
  celsius = data[3] * 0.5 - 41.0
  return celsius if OAT_MIN_C <= celsius <= OAT_MAX_C else None


class TraverseOutsideAirTemp:
  ADDRESS, BUS, MAX_AGE_NS = TRAVERSE_OAT_ADDRESS, TRAVERSE_OAT_BUS, OAT_MAX_AGE_NS
  decode = staticmethod(decode_outside_air_temp)

  def __init__(self):
    self.sample_ns = -1
    self.celsius: float | None = None

  def update(self, can_packets, now_ns: int) -> float | None:
    for sample_ns, frames in can_packets:
      if not self.sample_ns <= sample_ns <= now_ns or now_ns - sample_ns > self.MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if address == self.ADDRESS and bus == self.BUS:
          celsius = self.decode(data)
          if celsius is not None:
            self.celsius = celsius
            self.sample_ns = sample_ns
    if self.celsius is not None and 0 <= now_ns - self.sample_ns <= self.MAX_AGE_NS:
      return self.celsius
    return None


class ElantraOutsideAirTemp(TraverseOutsideAirTemp):
  ADDRESS, BUS, MAX_AGE_NS = 0x044, 0, 4_000_000_000
  decode = staticmethod(decode_elantra_outside_air_temp)


def outside_air_temp_c(car_state) -> float | None:
  """Valid display temperature from carState, or None (unsupported, stale, or invalid)."""
  oat = getattr(car_state, "outsideAirTemp", None)
  if not getattr(oat, "valid", False):
    return None
  try:
    celsius = float(getattr(oat, "celsius", None))
  except (TypeError, ValueError):
    return None
  return celsius if OAT_MIN_C <= celsius <= OAT_MAX_C else None
