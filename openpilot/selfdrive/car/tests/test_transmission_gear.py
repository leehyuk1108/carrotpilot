import pytest

from openpilot.selfdrive.car.transmission_gear import (
  GEAR_MAX_AGE_NS, TraverseTransmissionGear, decode_transmission_gear, fill_transmission_gear,
)

NOW = 10_000_000_000


def frame(data: str, address: int = 0x1F5, bus: int = 0):
  return address, bytes.fromhex(data), bus


@pytest.mark.parametrize("data,expected", [   # as logged on the Traverse, Dec 2026
  ("0101000400000900", (1, 1)), ("4404000400000900", (4, 4)), ("4303000400000900", (3, 3)),
  ("0f0f000100000800", (0, 0)), ("0c0c000600000900", (0, 0)),
  ("0112000400000900", (1, 2)),   # told to go to 2nd, still in 1st, byte1 bit4 the change under way
  ("01010004000009", None),
])
def test_decode(data, expected):
  assert decode_transmission_gear(bytes.fromhex(data)) == expected


def test_only_its_own_frame_and_only_while_it_is_fresh():
  gear = TraverseTransmissionGear()
  assert gear.update([(NOW, [frame("0202000400000900", bus=1), frame("0202000400000900", bus=128),
                             frame("0202000400000900", address=0x1F4)])], NOW) is None
  assert gear.update([(NOW, [frame("0202000400000900")]), (NOW - 1, [frame("0101000400000900")])], NOW) == (2, 2)
  assert gear.update([], NOW + GEAR_MAX_AGE_NS) == (2, 2)
  assert gear.update([], NOW + GEAR_MAX_AGE_NS + 1) is None


def test_car_state_round_trip():
  from opendbc.car import structs
  cs = structs.CarState.new_message()
  assert cs.transmissionGear.valid is False
  fill_transmission_gear(cs.transmissionGear, (3, 4))
  with structs.CarState.from_bytes(cs.to_bytes()) as copy:
    assert (copy.transmissionGear.valid, copy.transmissionGear.engaged, copy.transmissionGear.commanded) == (True, 3, 4)
  fill_transmission_gear(cs.transmissionGear, None)
  assert (cs.transmissionGear.valid, cs.transmissionGear.engaged, cs.transmissionGear.commanded) == (False, 0, 0)
