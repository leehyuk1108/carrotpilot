"""Receive-only Hyundai Elantra AD (HYUNDAI_ELANTRA) lamps, for display: the HUD's and the web's own car.

All on bus 0, little-endian bits as in hyundai_kia_generic.dbc, from one 1.6 diesel's 37 logged minutes:
- CGW1 0x541 (10 Hz and on change) bit31 low beam, bit32 high beam: the road in front of the parked car went from 3 to 43
  and from 43 to 97 (video brightness) within 0.1 s of them, at every one of 17 changes of the light switch and lever.
- CGW2 0x553 (5 Hz) bit22 the outside tail/parking lamps: on with the switch at parking, low beam or auto in the dark.
- TCS13 0x394 (50 Hz) brake lamp: bit11 is on only while the cruise control brakes and off under the driver's foot, which
  DriverOverride (bits45-46) = 2 tells. Both together are what Hyundai's carState.brakeLights has. The lamp itself was
  never in a picture.

The hazard switch (CGW1 bits33-34 by its DBC name) was never on in these logs, so it stays unknown (None), never "off".
Same interface as hazard_lights.TraverseHazardLights. Never used for control.
"""

LAMP_BUS = 0
CGW1_ADDRESS = 0x541
CGW2_ADDRESS = 0x553
TCS13_ADDRESS = 0x394
MAX_AGE_NS = {CGW1_ADDRESS: 1_000_000_000, CGW2_ADDRESS: 1_500_000_000, TCS13_ADDRESS: 500_000_000}
BRAKING_DRIVER = 2      # TCS13 DriverOverride


def decode_beams(data: bytes) -> tuple[bool, bool] | None:
  """CGW1: (low beam, high beam)."""
  return (bool(data[3] & 0x80), bool(data[4] & 0x01)) if len(data) == 8 else None


def decode_tail(data: bytes) -> bool | None:
  """CGW2: the outside tail/parking lamps."""
  return bool(data[2] & 0x40) if len(data) == 8 else None


def decode_brake(data: bytes) -> bool | None:
  """TCS13: the brake lamp, lit by the cruise control or by the driver."""
  return bool(data[1] & 0x08) or (data[5] >> 5) & 3 == BRAKING_DRIVER if len(data) == 8 else None


DECODERS = {CGW1_ADDRESS: decode_beams, CGW2_ADDRESS: decode_tail, TCS13_ADDRESS: decode_brake}


class ElantraLamps:
  def __init__(self):
    self.seen: dict[int, tuple] = {}         # address: (when, what)
    self.brake_lights: bool | None = None    # the last update's, None while its frame is missing or stale
    self.exterior_lamps: tuple[bool, bool, bool] | None = None   # likewise: (tail/parking, low beam, high beam)

  def update(self, can_packets, now_ns: int) -> bool | None:
    """Reads the new frames. The hazards, as TraverseHazardLights.update gives them, are not known on this car."""
    for sample_ns, frames in can_packets:
      if sample_ns > now_ns:
        continue
      for address, data, bus in frames:
        if bus == LAMP_BUS and address in DECODERS and sample_ns >= self.seen.get(address, (-1,))[0]:
          value = DECODERS[address](data)
          if value is not None:
            self.seen[address] = (sample_ns, value)
    beams, tail = self._fresh(CGW1_ADDRESS, now_ns), self._fresh(CGW2_ADDRESS, now_ns)
    self.exterior_lamps = (tail, *beams) if beams is not None and tail is not None else None
    self.brake_lights = self._fresh(TCS13_ADDRESS, now_ns)
    return None

  def _fresh(self, address: int, now_ns: int):
    at, value = self.seen.get(address, (-1, None))
    return value if value is not None and 0 <= now_ns - at <= MAX_AGE_NS[address] else None
