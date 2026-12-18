"""The car facts the settings page's inactive_when rules test (services/settings.vehicle_facts_from_car_params)."""
import sys
import types
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.server.services import settings as settings_service


class _Tuning:
  def __init__(self, which):
    self._which = which

  def which(self):
    return self._which


def _cp(car="CHEVROLET_TRAVERSE", brand="gm", steer="torque", tuning="torque", op_long=True, flags=0, eps=b"",
        pcm_cruise=False, radar_unavailable=False):
  fw = [SimpleNamespace(ecu="eps", fwVersion=eps)] if eps else []
  return SimpleNamespace(carFingerprint=car, brand=brand, steerControlType=steer, lateralTuning=_Tuning(tuning),
                         openpilotLongitudinalControl=op_long, pcmCruise=pcm_cruise, radarUnavailable=radar_unavailable,
                         flags=flags, carFw=fw)


@pytest.fixture
def interfaces(monkeypatch):
  """opendbc.car.interfaces; on a Mac without the native params build, with a bare Params stand-in only for the
  import (the functions used here never touch Params, and no stand-in path exists that cleanup could remove)."""
  try:
    from opendbc.car import interfaces as module
    yield module
    return
  except ModuleNotFoundError:
    pass
  import opendbc.car as car_package
  stub = types.ModuleType("openpilot.common.params")
  stub.Params = object
  monkeypatch.setitem(sys.modules, "openpilot.common.params", stub)
  from opendbc.car import interfaces as module
  try:
    yield module
  finally:   # do not leave the stand-in bound for other tests
    sys.modules.pop("opendbc.car.interfaces", None)
    if getattr(car_package, "interfaces", None) is module:
      delattr(car_package, "interfaces")


def test_traverse_facts_match_how_the_car_interface_decides_nnff(monkeypatch, interfaces):
  seen = {}

  def fake_model_path(car, eps, *, allow_substitute=False):
    seen.update(car=car, eps=eps, allow_substitute=allow_substitute)
    return "/models/CHEVROLET_TRAILBLAZER.json"

  monkeypatch.setattr(interfaces, "get_nn_model_path", fake_model_path)
  facts = settings_service.vehicle_facts_from_car_params(_cp(eps=b"\x00abc"))
  assert facts["car"] == "CHEVROLET_TRAVERSE" and facts["brand"] == "gm"
  assert facts["steer_control"] == "torque" and facts["lateral"] == "torque" and facts["op_long"] is True
  assert facts["pcm_cruise"] is False and facts["radar_unavailable"] is False
  assert facts["nnff_model"] is True
  assert facts["comma_nn_first"] is False   # no comma NN for the Traverse
  # The same text the car interface matches models with: str() of the firmware bytes, with substitutes allowed
  assert seen == {"car": "CHEVROLET_TRAVERSE", "eps": str(b"\x00abc"), "allow_substitute": True}


def test_angle_and_pid_cars_report_their_lateral_controller(monkeypatch, interfaces):
  monkeypatch.setattr(interfaces, "get_nn_model_path", lambda *a, **k: None)
  angle = settings_service.vehicle_facts_from_car_params(_cp(car="HYUNDAI_IONIQ_5_PE", brand="hyundai", steer="angle"))
  assert angle["steer_control"] == "angle" and angle["lateral"] == "angle" and angle["nnff_model"] is False
  pid = settings_service.vehicle_facts_from_car_params(_cp(car="CHEVROLET_VOLT", tuning="pid"))
  assert pid["lateral"] == "pid"
  assert pid["comma_nn_first"] is False   # the Volt 2017-18 has comma's NN but uses NNFF first


def test_comma_nn_car_outside_the_nnff_first_list(monkeypatch, interfaces, tmp_path):
  # Today comma's list holds only the four Chevrolets that use NNFF first, so a stand-in list shows the other case
  weights = tmp_path / "neural_ff_weights.json"
  weights.write_text('{"TOYOTA_STAND_IN": {}, "CHEVROLET_VOLT": {}}', encoding="utf-8")
  monkeypatch.setattr(interfaces, "NEURAL_PARAMS_PATH", str(weights))
  monkeypatch.setattr(interfaces, "get_nn_model_path", lambda *a, **k: None)
  facts = settings_service.vehicle_facts_from_car_params(_cp(car="TOYOTA_STAND_IN", brand="toyota"))
  assert facts["comma_nn_first"] is True
  volt = settings_service.vehicle_facts_from_car_params(_cp(car="CHEVROLET_VOLT", tuning="pid"))
  assert volt["comma_nn_first"] is False


def test_no_car_yet_gives_no_facts():
  assert settings_service.vehicle_facts_from_car_params(_cp(car="")) == {}
  assert settings_service.current_vehicle_facts(SimpleNamespace(get=lambda key: None)) == {}


def test_unreadable_parts_are_left_out_not_guessed(monkeypatch):
  import builtins
  real_import = builtins.__import__

  def no_opendbc(name, *args, **kwargs):
    if name == "opendbc.car" or name.startswith("opendbc.car.interfaces"):
      raise ImportError(name)
    return real_import(name, *args, **kwargs)

  monkeypatch.setattr(builtins, "__import__", no_opendbc)
  facts = settings_service.vehicle_facts_from_car_params(_cp())
  assert "nnff_model" not in facts and "comma_nn_first" not in facts
  assert facts["car"] == "CHEVROLET_TRAVERSE"


@pytest.fixture
def catalog_payload(monkeypatch):
  pytest.importorskip("msgq.ipc_pyx")   # the features package needs the native messaging build (device, CI)
  from openpilot.selfdrive.carrot.server.features import settings as settings_feature
  monkeypatch.setattr(settings_feature, "current_vehicle_facts", lambda: {"car": "CHEVROLET_TRAVERSE", "brand": "gm"})
  return settings_feature._settings_catalog_payload(vehicle_brand="gm")


def test_catalog_carries_the_car_and_the_named_conditions(catalog_payload):
  assert catalog_payload["vehicle"] == {"car": "CHEVROLET_TRAVERSE", "brand": "gm"}
  assert "nnff_steering" in catalog_payload["setting_conditions"]
  items = {item["name"]: item for group in catalog_payload["items_by_group"].values() for item in group}
  assert items["LateralTorqueKd"]["inactive_when"]
  assert not items["NNFF"].get("search_only")
