"""Receive-only gear of the transmission, for display.

GM, ECM 0x1F5 (40 Hz, bus0): byte0 bits3-0 the gear it is in, byte1 bits3-0 the one it was told to go to; 1..10, anything
else (12, 13, 14, 15) in P, R and N and on a car without gears. In the logs of a Traverse (9-speed), a Malibu and a Regal
(6), a Trailblazer, an Acadia, a Yukon and two Escalades (8 and 10) engine speed over road speed follows byte0 in every gear
seen, and in all 276 upshifts byte1 changed first, a median 1.1 s ahead.

Hyundai and Kia (CAN), TCU12 0x112 CUR_GR: byte1 bits3-0 the gear it is in; 0 in P and N, 14 in R. In the logs of an
Elantra (7-speed) engine speed over road speed follows it in every gear. TCU13's CF_Tcu_TarGr says nothing ahead of it there.
Their engine speed is EMS11 0x316, which carState does not read.
"""
from openpilot.selfdrive.car.vehicle_care import decode_elantra_rpm

GM_GEAR_ADDRESS = 0x1F5
HYUNDAI_GEAR_ADDRESS = 0x112
HYUNDAI_RPM_ADDRESS = 0x316
GEAR_BUS = 0
GEAR_MAX_AGE_NS = 500_000_000
GEARS = range(1, 11)
HYUNDAI_GEARS = range(1, 9)


def decode_gm_gear(data: bytes) -> tuple[int, int] | None:
  """(engaged, commanded), 0 for no forward gear."""
  if len(data) != 8:
    return None
  engaged, commanded = data[0] & 0x0F, data[1] & 0x0F
  return (engaged if engaged in GEARS else 0), (commanded if commanded in GEARS else 0)


def decode_hyundai_gear(data: bytes) -> tuple[int, int] | None:
  if len(data) != 8:
    return None
  engaged = data[1] & 0x0F
  return (engaged if engaged in HYUNDAI_GEARS else 0), 0


class TransmissionGear:
  """What the decoders last read, while it is fresh. update returns the gears, rpm the engine speed."""
  def __init__(self, gear_address: int, decode_gear, rpm_address: int = -1):
    self.decoders = {gear_address: decode_gear}
    if rpm_address >= 0:
      self.decoders[rpm_address] = decode_elantra_rpm
    self.gear_address, self.rpm_address = gear_address, rpm_address
    self.seen: dict = {}     # address: (when, what)

  def update(self, can_packets, now_ns: int) -> tuple[int, int] | None:
    for sample_ns, frames in can_packets:
      if sample_ns > now_ns or now_ns - sample_ns > GEAR_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if bus == GEAR_BUS and address in self.decoders and sample_ns >= self.seen.get(address, (-1,))[0]:
          value = self.decoders[address](data)
          if value is not None:
            self.seen[address] = (sample_ns, value)
    return self._fresh(self.gear_address, now_ns)

  def rpm(self, now_ns: int) -> float | None:
    return self._fresh(self.rpm_address, now_ns)

  def _fresh(self, address: int, now_ns: int):
    at, value = self.seen.get(address, (-1, None))
    return value if value is not None and 0 <= now_ns - at <= GEAR_MAX_AGE_NS else None


def gm_transmission_gear() -> TransmissionGear:
  return TransmissionGear(GM_GEAR_ADDRESS, decode_gm_gear)


def hyundai_transmission_gear() -> TransmissionGear:
  return TransmissionGear(HYUNDAI_GEAR_ADDRESS, decode_hyundai_gear, HYUNDAI_RPM_ADDRESS)


def fill_transmission_gear(message, gears: tuple[int, int] | None) -> None:
  message.valid = gears is not None
  message.engaged, message.commanded = gears or (0, 0)
