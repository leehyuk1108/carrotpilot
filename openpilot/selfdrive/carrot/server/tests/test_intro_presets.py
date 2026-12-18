"""First-run intro: the Hyundai harness presets stay off other brands, and the car list groups every car under a maker."""
import asyncio
import importlib
import sys
import types
from pathlib import Path

import pytest

FEATURES = "openpilot.selfdrive.carrot.server.features"


@pytest.fixture(scope="module")
def mods():
  """features/__init__.py pulls in every route module, some of which need msgq (not built on a Mac).
  Stand in an empty package with the real path so only the modules under test load."""
  saved = {name: sys.modules.get(name) for name in (FEATURES, f"{FEATURES}.cars", f"{FEATURES}.intro",
                                                     f"{FEATURES}.intro.presets", f"{FEATURES}.intro.routes",
                                                     f"{FEATURES}.intro.state")}
  pkg = types.ModuleType(FEATURES)
  pkg.__path__ = [str(Path(__file__).resolve().parents[1] / "features")]
  sys.modules[FEATURES] = pkg
  for name in list(saved)[1:]:
    sys.modules.pop(name, None)
  try:
    yield types.SimpleNamespace(cars=importlib.import_module(f"{FEATURES}.cars"),
                                presets=importlib.import_module(f"{FEATURES}.intro.presets"),
                                routes=importlib.import_module(f"{FEATURES}.intro.routes"))
  finally:
    for name, module in saved.items():
      if module is None:
        sys.modules.pop(name, None)
      else:
        sys.modules[name] = module


def test_presets_follow_the_selected_car_first(mods):
  presets = mods.presets
  assert presets.preset_allowed_for("Hyundai Sonata 2020", "gm")
  assert presets.preset_allowed_for("Kia EV6 2022", "")
  assert presets.preset_allowed_for("Genesis GV80 2023", None)
  assert not presets.preset_allowed_for("Chevrolet Traverse 2022-23", "hyundai")
  assert not presets.preset_allowed_for("CT6-2019 Advanced ACC", "")


def test_presets_fall_back_to_the_last_start_brand_then_allow_when_unknown(mods):
  presets = mods.presets
  for unset in ("", "MOCK", "mock", None):
    assert not presets.preset_allowed_for(unset, "gm")
    assert presets.preset_allowed_for(unset, "hyundai")
    # Fresh device: no car chosen, never started with one. Keep the old behaviour.
    assert presets.preset_allowed_for(unset, "")


class _Request:
  def __init__(self, body):
    self._body = body

  async def json(self):
    return self._body


def _apply(mods, monkeypatch, selected, brand):
  routes = mods.routes
  written = []
  monkeypatch.setattr(routes, "HAS_PARAMS", True)
  monkeypatch.setattr(routes, "_preset_car", lambda: (selected, brand))
  monkeypatch.setattr(routes, "_apply_preset_sync", lambda name: written.append(name) or {"applied": {"X": 1}, "failed": {}})
  response = asyncio.run(routes.api_apply_preset(_Request({"preset": "stock"})))
  return response.status, written


def test_api_refuses_a_preset_for_a_gm_car(mods, monkeypatch):
  status, written = _apply(mods, monkeypatch, "Chevrolet Traverse 2022-23", "gm")
  assert status == 409
  assert written == []


def test_api_still_applies_a_preset_for_a_hyundai_car(mods, monkeypatch):
  status, written = _apply(mods, monkeypatch, "Hyundai Ioniq 5 (with HDA II) 2022-24", "hyundai")
  assert status == 200
  assert written == ["stock"]


def test_car_names_without_the_maker_word_are_grouped_under_their_maker(mods, tmp_path, monkeypatch):
  cars = mods.cars
  (tmp_path / "SupportedCars").write_text("CT6-2019 Advanced ACC\nCadillac XT4 2023\n", encoding="utf-8")
  monkeypatch.setattr(cars, "SUPPORTED_CAR_GLOB", str(tmp_path / "SupportedCars*"))
  monkeypatch.setattr(cars, "SUPPORTED_CAR_BRANDS", ())
  _, makers = cars.load_supported_cars()
  assert "CT6-2019" not in makers
  # The name itself stays whole: CarSelected3 must match the opendbc doc name exactly.
  assert makers["Cadillac"] == ["CT6-2019 Advanced ACC", "Cadillac XT4 2023"]
