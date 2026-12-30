"""ClusterHudDisplayMode (same name and range as huni6 cluster_egpu): which external HUD layout to show. 0 off,
1 the current layout (default), 2 the speed / road scene / guidance layout, 5 the HLV cluster, which 4 (over the camera's
picture) is too, and 3 since the custom cluster became one with it; 6 draws layout 1 until it exists."""
import importlib
import json
import sys
import types
from pathlib import Path

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
ROOT = CARROT_DIR.parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

from cluster_config import (
  CLUSTER_DISPLAY_MODE_CURRENT,
  CLUSTER_DISPLAY_MODE_DEFAULT,
  CLUSTER_DISPLAY_MODE_OFF,
  CLUSTER_DISPLAY_MODE_PARAM,
  cluster_display_layout,
  normalize_cluster_display_mode,
)


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get_int(self, key):
    value = self.values.get(key)
    if isinstance(value, Exception):
      raise value
    if value is None:
      raise KeyError(key)
    return value

  def get_bool(self, key):
    return bool(self.values.get(key))


@pytest.mark.parametrize("value, mode", [
  (0, 0), (1, 1), (2, 2), (6, 6), (3, 5), ("3", 5), (b"4", 4), (" 5 ", 5),
  (7, 1), (-1, 1), (None, 1), ("x", 1), (True, 1), (2.0, 2),
])
def test_display_mode_is_0_to_6_and_defaults_to_the_current_layout(value, mode):
  assert normalize_cluster_display_mode(value) == mode
  assert CLUSTER_DISPLAY_MODE_DEFAULT == CLUSTER_DISPLAY_MODE_CURRENT == 1


def test_slots_without_a_layout_draw_the_current_one():
  assert cluster_display_layout(0) == CLUSTER_DISPLAY_MODE_OFF
  assert [cluster_display_layout(m) for m in range(1, 7)] == [1, 2, 3, 3, 3, 1]
  assert cluster_display_layout(None) == 1


@pytest.fixture
def cluster_autorun(monkeypatch):
  params_module = types.ModuleType("openpilot.common.params")
  params_module.Params = lambda *_args, **_kwargs: pytest.fail("tests pass their own params")
  hardware_module = types.ModuleType("openpilot.system.hardware")
  hardware_module.TICI = False
  monkeypatch.setitem(sys.modules, "openpilot.common.params", params_module)
  monkeypatch.setitem(sys.modules, "openpilot.system.hardware", hardware_module)
  module_name = "openpilot.selfdrive.carrot.cluster_autorun"
  monkeypatch.delitem(sys.modules, module_name, raising=False)
  return importlib.import_module(module_name)


def test_autorun_keeps_the_panel_dark_only_for_mode_0(cluster_autorun):
  onroad = {"IsOnroad": True, "ClusterHudDebug": 0}
  assert cluster_autorun._hud_output_allowed(FakeParams({**onroad, CLUSTER_DISPLAY_MODE_PARAM: 1}))
  assert cluster_autorun._hud_output_allowed(FakeParams({**onroad, CLUSTER_DISPLAY_MODE_PARAM: 6}))
  off = FakeParams({**onroad, "ClusterHudDebug": 3, CLUSTER_DISPLAY_MODE_PARAM: 0})
  assert not cluster_autorun._hud_output_allowed(off), "0 wins even over the debug keep-on"
  assert cluster_autorun._hud_output_off_reason(off) == "ClusterHudDisplayMode=0"
  missing = FakeParams({**onroad})
  assert cluster_autorun._hud_output_allowed(missing), "a missing value counts as the default (on)"
  parked = FakeParams({"IsOnroad": False, "ClusterHudDebug": 0, CLUSTER_DISPLAY_MODE_PARAM: 1})
  assert not cluster_autorun._hud_output_allowed(parked)
  assert cluster_autorun._hud_output_off_reason(parked) == "ClusterHudDebug=0 and IsOnroad=0"


def test_registered_as_persistent_int_defaulting_to_1_and_listed_in_settings():
  keys = (ROOT / "common" / "params_keys.h").read_text(encoding="utf-8")
  assert '{"ClusterHudDisplayMode", {PERSISTENT, INT, "1"}},' in keys
  catalog = json.loads((ROOT / "selfdrive" / "carrot_settings.json").read_text(encoding="utf-8"))
  entries = []

  def walk(x):
    if isinstance(x, dict):
      if x.get("name") == CLUSTER_DISPLAY_MODE_PARAM and "default" in x:
        entries.append(x)
      for v in x.values():
        walk(v)
    elif isinstance(x, list):
      for v in x:
        walk(v)
  walk(catalog)
  assert len(entries) == 1
  entry = entries[0]
  assert (entry["min"], entry["max"], entry["default"], entry["control"]) == (0, 6, 1, "select")
  assert all(len(entry["options"][lang]) == 7 for lang in ("ko", "en", "zh"))
  assert CLUSTER_DISPLAY_MODE_PARAM in json.dumps(catalog["categories"] if "categories" in catalog else catalog)
