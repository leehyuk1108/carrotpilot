"""DisableMinSteerSpeed does nothing on GM: the EPS puts out no torque below about 8 km/h (user request 2026-12-26)."""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.gm.tests.test_display_speed import MemoryParams, runtime  # noqa: F401
from opendbc.car.gm.values import CAR


def min_speeds(interface, candidate, monkeypatch):
  """km/h with the setting off and on"""
  speeds = []
  for disabled in (False, True):
    monkeypatch.setattr(MemoryParams, "get_bool", lambda self, key, on=disabled: on and key == "DisableMinSteerSpeed")
    speeds.append(interface.get_params(candidate, gen_empty_fingerprint(), [], True, False, False).minSteerSpeed * 3.6)
  return speeds


@pytest.mark.parametrize("candidate", [CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_BOLT_ACC_PEDAL, CAR.CHEVROLET_BOLT_CC,
                                       CAR.CHEVROLET_TRAVERSE, CAR.CHEVROLET_TRAILBLAZER, CAR.CHEVROLET_MALIBU_ASCM])
def test_gm_keeps_its_minimum(runtime, candidate, monkeypatch):  # noqa: F811
  off, on = min_speeds(runtime.interface.CarInterface, candidate, monkeypatch)
  assert off == on >= 10 - 1e-3


def test_other_cars_still_drop_theirs(runtime, monkeypatch):  # noqa: F811
  from opendbc.car.chrysler.interface import CarInterface
  from opendbc.car.chrysler.values import CAR as CHRYSLER
  off, on = min_speeds(CarInterface, CHRYSLER.CHRYSLER_PACIFICA_2018, monkeypatch)
  assert off > 0 and on == 0
