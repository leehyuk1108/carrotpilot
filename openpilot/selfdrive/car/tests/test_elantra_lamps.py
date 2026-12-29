"""Elantra AD lamps and stock camera lines for the screens: real frames of 2026-12-29 (0000009e--b514d31601)."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from openpilot.selfdrive.car.elantra_lamps import CGW1_ADDRESS, CGW2_ADDRESS, MAX_AGE_NS, TCS13_ADDRESS, ElantraLamps
from openpilot.selfdrive.car.stock_lane_markings import (
  ELANTRA_LANE_FRAMES, STOCK_LANE_MAX_AGE_NS, UNKNOWN_LANES, ElantraStockLaneMarkings, decode_elantra_lane, stock_lane_codes, stock_lane_sample_fresh,
)

MS = 1_000_000
T = 5_000 * MS
OFF, PARKING, LOW, HIGH = (bytes.fromhex(h) for h in ("030400000000001c", "030400004000001c", "030400808000001c", "030400808100081c"))
AUTO_LOW = bytes.fromhex("03040080e000000c")
TAIL_ON, TAIL_OFF = bytes.fromhex("000051020100c000"), bytes.fromhex("000011000100c000")
FOOT, CRUISE, NOT_BRAKING = bytes.fromhex("00a0000034439f82"), bytes.fromhex("b01b0000b0035682"), bytes.fromhex("00000000ef031f82")
SOLID, DASHED = bytes.fromhex("3157dfff1f05103d"), bytes.fromhex("73a70000600710ad")


def lamps(*frames, at=T, bus=0):
  one = ElantraLamps()
  assert one.update([(at, [(address, data, bus) for address, data in frames])], at) is None       # the hazards are not known
  return one


@pytest.mark.parametrize("beams,tail,expected", [
  (OFF, TAIL_OFF, (False, False, False)), (PARKING, TAIL_ON, (True, False, False)), (LOW, TAIL_ON, (True, True, False)),
  (AUTO_LOW, TAIL_ON, (True, True, False)), (HIGH, TAIL_ON, (True, True, True))])
def test_the_light_switch_as_it_was_turned(beams, tail, expected):
  assert lamps((CGW1_ADDRESS, beams), (CGW2_ADDRESS, tail)).exterior_lamps == expected


@pytest.mark.parametrize("data,expected", [(FOOT, True), (CRUISE, True), (NOT_BRAKING, False)])
def test_the_brake_lamp_is_the_drivers_or_the_cruise_controls(data, expected):
  assert lamps((TCS13_ADDRESS, data)).brake_lights is expected


def test_what_does_not_come_is_unknown_and_never_off():
  one = lamps((CGW1_ADDRESS, LOW))
  assert one.exterior_lamps is None and one.brake_lights is None        # half of the lamps says nothing of the others
  one = lamps((CGW1_ADDRESS, LOW), (CGW2_ADDRESS, TAIL_ON), (TCS13_ADDRESS, FOOT))
  one.update([], T + MAX_AGE_NS[TCS13_ADDRESS])
  assert one.brake_lights is True
  one.update([], T + MAX_AGE_NS[TCS13_ADDRESS] + 1)
  assert one.brake_lights is None and one.exterior_lamps == (True, True, False)
  one.update([], T + MAX_AGE_NS[CGW1_ADDRESS] + 1)
  assert one.exterior_lamps is None
  assert lamps((CGW1_ADDRESS, LOW), (CGW2_ADDRESS, TAIL_ON), (TCS13_ADDRESS, FOOT), bus=128).brake_lights is None       # an echo
  assert lamps((CGW1_ADDRESS, LOW[:4]), (CGW2_ADDRESS, TAIL_ON[:4]), (TCS13_ADDRESS, FOOT[:4])).exterior_lamps is None


def camera(lane, left, right, first, count, now=None):
  got = None
  for i in range(first, first + count):
    at = T + i * 40 * MS
    got = lane.update([(at, [(0x766, left, 1), (0x768, right, 1)])], at if now is None else now)
  return got


def test_the_cameras_lines():
  assert (decode_elantra_lane(SOLID), decode_elantra_lane(DASHED)) == (1, 0)
  assert decode_elantra_lane(bytes([SOLID[0] & 0xCF | 0x20]) + SOLID[1:]) == -1       # not sure of it
  assert decode_elantra_lane(bytes([0x34]) + bytes(7)) == decode_elantra_lane(bytes([0x30]) + bytes(7)) == -1 and decode_elantra_lane(SOLID[:7]) is None
  lane = ElantraStockLaneMarkings()
  assert lane.update([], T) is None                                                   # a car without this camera
  assert camera(lane, SOLID, DASHED, 0, ELANTRA_LANE_FRAMES - 1) == UNKNOWN_LANES
  assert camera(lane, SOLID, DASHED, ELANTRA_LANE_FRAMES - 1, 1) == (1, 0)
  assert camera(lane, DASHED, DASHED, 10, ELANTRA_LANE_FRAMES - 1) == (1, 0)          # shorter than that it was a slip
  assert camera(lane, SOLID, DASHED, 20, 1) == (1, 0)
  assert camera(lane, DASHED, SOLID, 21, ELANTRA_LANE_FRAMES) == (0, 1)
  last = T + (20 + ELANTRA_LANE_FRAMES) * 40 * MS
  assert lane.update([], last + STOCK_LANE_MAX_AGE_NS) == (0, 1) and lane.update([], last + STOCK_LANE_MAX_AGE_NS + 1) is None
  other = ElantraStockLaneMarkings()
  assert other.update([(T, [(0x766, SOLID, 0), (0x76C, SOLID, 1)])] * 9, T) is None   # another bus, the line beside the next lane


def card_blocks():
  """The two blocks of card's state_update that fill these, as they stand there."""
  tree = ast.parse((Path(__file__).resolve().parents[1] / "card.py").read_text())
  update = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "state_update")
  asked = "self.display_lane_markings is not None", "self.hazard_lights is not None"
  blocks = [n for n in update.body if isinstance(n, ast.If) and ast.unparse(n.test) in asked]
  assert len(blocks) == 2
  return compile(ast.Module(blocks, []), "card.py", "exec")


def test_card_publishes_them_for_the_screens_and_for_no_lane_change():
  code, me = card_blocks(), SimpleNamespace(display_lane_markings=ElantraStockLaneMarkings(), hazard_lights=ElantraLamps())

  def publish(can_list, now, **car):
    state = structs.CarState.new_message(**{"canValid": True, "brakeLights": True, **car})
    exec(code, {"self": me, "CS": state, "can_list": can_list, "REPLAY": False, "UNKNOWN_LANES": UNKNOWN_LANES, "cloudlog": None,
                "lane_boottime_ns": lambda: now})
    return state
  frames = [(CGW1_ADDRESS, HIGH, 0), (CGW2_ADDRESS, TAIL_ON, 0), (TCS13_ADDRESS, CRUISE, 0), (0x766, SOLID, 1), (0x768, DASHED, 1)]
  for i in range(ELANTRA_LANE_FRAMES):
    now = T + i * 40 * MS
    state = publish([(now, frames)], now)
  assert state.brakeLightsValid and state.brakeLights and not state.hazardLights
  got = state.exteriorLamps
  assert got.valid and got.parkingLights and got.lowBeam and got.highBeam
  lane = state.stockLaneMarkings
  assert lane.displayOnly and (lane.left, lane.right) == (1, 0)
  # what decides lane changes (desire_helper, modeld, pass_nudge) asks for these, and finds nothing
  assert not lane.supported and lane.sampleMonoTime == 0
  assert stock_lane_codes(state) is None and not stock_lane_sample_fresh(state, now)
  state = publish([], now, canValid=False)
  assert not (state.brakeLightsValid or state.exteriorLamps.valid or state.stockLaneMarkings.displayOnly)
  assert (state.stockLaneMarkings.left, state.stockLaneMarkings.right) == UNKNOWN_LANES
