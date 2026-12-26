"""Receive-only gear of the Traverse's 9-speed, for display.

ECM 0x1F5 (40 Hz, bus0): byte0 bits3-0 the gear it is in, byte1 bits3-0 the one it was told to go to; 1..9, anything
else (12, 13, 14, 15) in P, R and N. In the Dec 2026 logs engine speed over road speed follows byte0 in every gear, and
byte1 changes a median 1.0 s before it.
"""

TRAVERSE_GEAR_ADDRESS = 0x1F5
TRAVERSE_GEAR_BUS = 0
GEAR_MAX_AGE_NS = 500_000_000
GEARS = range(1, 10)


def decode_transmission_gear(data: bytes) -> tuple[int, int] | None:
  """(engaged, commanded), 0 for no forward gear."""
  if len(data) != 8:
    return None
  engaged, commanded = data[0] & 0x0F, data[1] & 0x0F
  return (engaged if engaged in GEARS else 0), (commanded if commanded in GEARS else 0)


class TraverseTransmissionGear:
  def __init__(self):
    self.sample_ns = -1
    self.gears: tuple[int, int] | None = None

  def update(self, can_packets, now_ns: int) -> tuple[int, int] | None:
    for sample_ns, frames in can_packets:
      if not self.sample_ns <= sample_ns <= now_ns or now_ns - sample_ns > GEAR_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if address == TRAVERSE_GEAR_ADDRESS and bus == TRAVERSE_GEAR_BUS:
          gears = decode_transmission_gear(data)
          if gears is not None:
            self.gears, self.sample_ns = gears, sample_ns
    return self.gears if self.gears is not None and 0 <= now_ns - self.sample_ns <= GEAR_MAX_AGE_NS else None


def fill_transmission_gear(message, gears: tuple[int, int] | None) -> None:
  message.valid = gears is not None
  message.engaged, message.commanded = gears or (0, 0)
