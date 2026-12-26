import pytest

from openpilot.selfdrive.car.transmission_gear import (
  GEAR_MAX_AGE_NS, decode_gm_gear, decode_hyundai_gear, fill_transmission_gear, gm_transmission_gear, hyundai_transmission_gear,
)

NOW = 10_000_000_000


def frame(data: str, address: int = 0x1F5, bus: int = 0):
  return address, bytes.fromhex(data), bus


@pytest.mark.parametrize("data,expected", [   # as logged on the Traverse, Dec 2026
  ("0101000400000900", (1, 1)), ("4404000400000900", (4, 4)), ("4303000400000900", (3, 3)),
  ("0f0f000100000800", (0, 0)), ("0c0c000600000900", (0, 0)),
  ("0112000400000900", (1, 2)),   # told to go to 2nd, still in 1st, byte1 bit4 the change under way
  ("0a0a000400000a00", (10, 10)),
  ("01010004000009", None),
])
def test_decode(data, expected):
  assert decode_gm_gear(bytes.fromhex(data)) == expected


def test_only_its_own_frame_and_only_while_it_is_fresh():
  gear = gm_transmission_gear()
  assert gear.update([(NOW, [frame("0202000400000900", bus=1), frame("0202000400000900", bus=128),
                             frame("0202000400000900", address=0x1F4)])], NOW) is None
  assert gear.update([(NOW, [frame("0202000400000900")]), (NOW - 1, [frame("0101000400000900")])], NOW) == (2, 2)
  assert gear.update([], NOW + GEAR_MAX_AGE_NS) == (2, 2)
  assert gear.update([], NOW + GEAR_MAX_AGE_NS + 1) is None


def test_hyundai():
  assert [decode_hyundai_gear(bytes((0, 0xF0 | g, 0, 0, 0, 0, 0, 0))) for g in (0, 1, 7, 8, 9, 14)] == [
    (0, 0), (1, 0), (7, 0), (8, 0), (0, 0), (0, 0)], "P and N, the gears, R"
  assert decode_hyundai_gear(bytes(7)) is None
  gear = hyundai_transmission_gear()
  assert gear.update([], NOW) is None and gear.rpm(NOW) is None
  packet = (NOW, [frame("0003000000000000", address=0x112), frame("0000401f00000000", address=0x316),
                  frame("0005000000000000", address=0x112, bus=1)])
  assert gear.update([packet], NOW) == (3, 0) and gear.rpm(NOW) == 2000.0
  assert gear.update([(NOW + 1, [frame("0000ffff00000000", address=0x316)])], NOW + 1) == (3, 0)
  assert gear.rpm(NOW + 1) == 2000.0, "0xFFFF is no reading"
  assert gear.rpm(NOW + GEAR_MAX_AGE_NS + 1) is None
  assert gm_transmission_gear().rpm(NOW) is None


def test_car_state_round_trip():
  from opendbc.car import structs
  cs = structs.CarState.new_message()
  assert cs.transmissionGear.valid is False
  fill_transmission_gear(cs.transmissionGear, (3, 4))
  with structs.CarState.from_bytes(cs.to_bytes()) as copy:
    assert (copy.transmissionGear.valid, copy.transmissionGear.engaged, copy.transmissionGear.commanded) == (True, 3, 4)
  fill_transmission_gear(cs.transmissionGear, None)
  assert (cs.transmissionGear.valid, cs.transmissionGear.engaged, cs.transmissionGear.commanded) == (False, 0, 0)
