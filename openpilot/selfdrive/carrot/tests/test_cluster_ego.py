import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

from cluster_ego import bolt_lamps, ego_model
from cluster_route_replay import RouteLogParser, blend_frames, frame_to_state


@pytest.mark.parametrize("name", ["BOLT", "BOLT_EV", "BOLT_EUV", "BOLT_CC", "BOLT_ACC_PEDAL"])
def test_all_bolts_use_the_same_ego(name):
  assert ego_model("CHEVROLET_" + name) == "bolt"
  assert ego_model("CHEVROLET_TRAVERSE") == "traverse"
  assert ego_model("CHEVROLET_VOLT") == ego_model("") == "generic"
  assert ego_model("HYUNDAI_ELANTRA") == "elantra"      # and neither the one after it nor the i30, which look different
  assert ego_model("HYUNDAI_ELANTRA_2021") == ego_model("HYUNDAI_ELANTRA_GT_I30") == ego_model("HYUNDAI_ELANTRA_HEV_2021") == "generic"


def test_bolt_lamps_follow_the_bcm_not_the_pedal():
  for flags, beam in ((0, 0), (2, 1), (0x12, 2), (0x92, 3)):
    assert bolt_lamps(bytes([flags | 0x40, 0, 0x80, 0]), 0.2) == {
      "brake_lights": True, "hazard_lights": True, "exterior_lamps": beam,
    }
  assert not bolt_lamps(bytes(3), 0)
  assert not bolt_lamps(bytes(4), -1)
  assert not bolt_lamps(bytes(4), 3.1)


def test_bolt_lamps_survive_replay_but_expire_and_ignore_other_buses():
  parser = RouteLogParser(recompute_cutins=False)
  parser._update_car_params(NS(brand="gm", carFingerprint="CHEVROLET_BOLT_CC"))
  car = NS(canValid=True, brake=0.0, gearShifter="reverse")
  packet = NS(src=0, address=0x140, dat=bytes.fromhex("52028100"))
  parser._update_can_detections([packet], 10)
  parser._update_can_detections([NS(src=bus, address=0x140, dat=bytes(4)) for bus in (1, 2, 130)], 10.1)
  a, b = (parser._frame_from_car_state(car, t) for t in (10.2, 10.4))
  view = frame_to_state(blend_frames(a, b, 0.5))
  assert view.ego_model == "bolt" and view.gear_text == "R"
  assert view.exterior_lamps == 2 and view.hazard_lights and view.brake_lights
  for invalid, t in ((NS(canValid=False), 11), (NS(canValid=True, canTimeout=True), 11), (car, 13.1)):
    assert parser._display_lamps(invalid, t)["exterior_lamps"] is None
  parser._update_car_params(NS(brand="gm", carFingerprint="CHEVROLET_TRAVERSE"))
  assert parser._display_lamps(car, 11)["brake_lights"] is None
