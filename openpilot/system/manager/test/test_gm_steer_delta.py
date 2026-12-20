"""The one-time 20/25 move of the GM 33 Hz cars' steering torque rate (gm_steer_delta.py, user request 2026-12-21)."""
import re
from pathlib import Path

import pytest

from openpilot.cereal import car
from openpilot.system.manager import gm_steer_delta as g

ROOT = Path(__file__).resolve().parents[3]


class FakeParams:
  def __init__(self, values):
    self.values = dict(values)
    self.writes = []

  def get(self, key):
    value = self.values.get(key)
    if isinstance(value, Exception):
      raise value
    return value

  def get_bool(self, key):
    return self.values.get(key) is True

  def put_int(self, key, value):
    assert type(value) is int
    self.values[key] = value
    self.writes.append((key, value))

  def put_bool(self, key, value):
    self.values[key] = bool(value)
    self.writes.append((key, bool(value)))


def car_params(brand, fingerprint):
  return car.CarParams.new_message(brand=brand, carFingerprint=fingerprint).to_bytes()


def stored(fingerprint="CHEVROLET_MALIBU_ASCM", brand="gm", up=0, down=0, **extra):
  return FakeParams({"CarParamsPersistent": car_params(brand, fingerprint), "CustomSteerDeltaUp": up,
                     "CustomSteerDeltaDown": down, g.APPLIED_PARAM: False, **extra})


def test_registered():
  keys = (ROOT / "common/params_keys.h").read_text()
  assert re.search(r'\{"GmSteerDelta2025Applied", \{PERSISTENT, BOOL, "0"\}\}', keys)
  manager = (ROOT / "system/manager/manager.py").read_text()
  # after the defaults are stored (so an unset rate reads 0) and before any process starts
  assert manager.index("params.put(k, default_value)") < manager.index("apply_gm_steer_delta_update(params)") \
    < manager.index("ensure_running(")


@pytest.mark.parametrize("fingerprint", ["CHEVROLET_TRAVERSE", "CHEVROLET_MALIBU_ASCM", "CHEVROLET_BOLT_EUV",
                                         "CHEVROLET_BOLT_ACC_PEDAL", "CHEVROLET_TRAILBLAZER", "CHEVROLET_MALIBU",
                                         "CHEVROLET_VOLT_2019"])
@pytest.mark.parametrize("up, down", [(0, 0), (10, 15), (0, 15), (10, 0)])
def test_the_33_hz_gm_cars_move_to_20_25_once(fingerprint, up, down):
  p = stored(fingerprint, up=up, down=down)
  assert g.apply_gm_steer_delta_update(p) == {"CustomSteerDeltaUp": 20, "CustomSteerDeltaDown": 25}
  assert (p.values["CustomSteerDeltaUp"], p.values["CustomSteerDeltaDown"], p.values[g.APPLIED_PARAM]) == (20, 25, True)
  # set back to 10/15 by the driver afterwards: kept
  p.values.update({"CustomSteerDeltaUp": 10, "CustomSteerDeltaDown": 15})
  p.writes.clear()
  assert g.apply_gm_steer_delta_update(p) == {} and p.writes == []


@pytest.mark.parametrize("up, down, want", [
  (20, 25, {}),                                    # the Traverse, already there
  (12, 18, {}),                                    # the driver's own values
  (12, 15, {"CustomSteerDeltaDown": 25}),          # each key on its own
  (10, 20, {"CustomSteerDeltaUp": 20}),
  (6, 8, {}),
  (None, None, {}),                                # unreadable: left as it is
])
def test_only_the_old_default_values_move(up, down, want):
  p = stored(up=up, down=down)
  assert g.apply_gm_steer_delta_update(p) == want
  assert p.values[g.APPLIED_PARAM] is True
  assert p.values["CustomSteerDeltaUp"] == want.get("CustomSteerDeltaUp", up)
  assert p.values["CustomSteerDeltaDown"] == want.get("CustomSteerDeltaDown", down)


@pytest.mark.parametrize("brand, fingerprint", [("gm", "CHEVROLET_VOLT"), ("gm", "CADILLAC_ESCALADE_ESV"),
                                                ("gm", "GMC_ACADIA"), ("hyundai", "HYUNDAI_IONIQ_5"),
                                                ("toyota", "TOYOTA_RAV4")])
def test_other_cars_are_left_alone_and_keep_waiting(brand, fingerprint):
  """The 25 Hz GM cars keep their own +5/-7 and other brands their values; the flag stays unset for a later GM car."""
  p = stored(fingerprint, brand=brand)
  assert g.apply_gm_steer_delta_update(p) == {} and p.writes == []


@pytest.mark.parametrize("cp", [None, b"", b"\x00garbage", OSError("read")])
def test_an_unknown_car_waits_for_the_next_start(cp):
  p = stored()
  p.values["CarParamsPersistent"] = cp
  assert g.apply_gm_steer_delta_update(p) == {} and p.writes == []
  p.values["CarParamsPersistent"] = car_params("gm", "CHEVROLET_BOLT_EUV")    # the first drive has run
  assert g.apply_gm_steer_delta_update(p) == {"CustomSteerDeltaUp": 20, "CustomSteerDeltaDown": 25}


def test_already_applied_does_nothing():
  p = stored(**{g.APPLIED_PARAM: True})
  assert g.apply_gm_steer_delta_update(p) == {} and p.writes == []


def test_every_33_hz_car_takes_20_25_inside_the_panda_limits():
  """The car controller clips a custom value to the panda's limits at the car's command rate; 20/25 is never clipped."""
  from opendbc.car.gm.values import CarControllerParams, FROGPILOT_STEER_TIMING_CAR
  for c in FROGPILOT_STEER_TIMING_CAR:
    params = CarControllerParams(car.CarParams.new_message(carFingerprint=str(c)))
    assert params.STEER_STEP == 3
    assert min(20, params.max_custom_steer_delta_up()) == 20 and min(25, params.PANDA_MAX_RATE_DOWN) == 25
