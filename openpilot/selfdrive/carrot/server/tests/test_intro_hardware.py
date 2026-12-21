"""First-run guide: the outside-monitor check reads USB ids from sysfs, and the monitor set is the custom cluster
with automatic brightness at 20 FPS (owner request 2026-12-21)."""
import asyncio
import importlib
import json
import sys
import types
from pathlib import Path

import pytest

FEATURES = "openpilot.selfdrive.carrot.server.features"


@pytest.fixture(scope="module")
def mods():
  """features/__init__.py pulls in every route module, some of which need msgq (not built on a Mac).
  Stand in an empty package with the real path so only the modules under test load."""
  names = (FEATURES, f"{FEATURES}.intro", f"{FEATURES}.intro.hardware", f"{FEATURES}.intro.presets",
           f"{FEATURES}.intro.routes", f"{FEATURES}.intro.state")
  saved = {name: sys.modules.get(name) for name in names}
  pkg = types.ModuleType(FEATURES)
  pkg.__path__ = [str(Path(__file__).resolve().parents[1] / "features")]
  sys.modules[FEATURES] = pkg
  for name in names[1:]:
    sys.modules.pop(name, None)
  try:
    yield types.SimpleNamespace(hardware=importlib.import_module(f"{FEATURES}.intro.hardware"),
                                routes=importlib.import_module(f"{FEATURES}.intro.routes"))
  finally:
    for name, module in saved.items():
      if module is None:
        sys.modules.pop(name, None)
      else:
        sys.modules[name] = module


def _usb(root: Path, entry: str, vendor: str, product: str):
  path = root / entry
  path.mkdir(parents=True)
  (path / "idVendor").write_text(vendor + "\n")
  (path / "idProduct").write_text(product + "\n")


def test_no_usb_display_is_not_found(mods, tmp_path):
  _usb(tmp_path, "1-1", "bbaa", "ddcc")     # the panda
  (tmp_path / "1-1:1.0").mkdir()             # an interface entry has no ids
  assert mods.hardware.find_cluster_monitor(str(tmp_path)) == {"found": False, "model": "", "supported": False}


def test_turzx_9_2_is_found_and_supported(mods, tmp_path):
  _usb(tmp_path, "1-1", "bbaa", "ddcc")
  _usb(tmp_path, "1-1.3", "1CBE", "0092")    # case does not matter
  assert mods.hardware.find_cluster_monitor(str(tmp_path)) == {"found": True, "model": "TURZX 9.2", "supported": True}


def test_the_12_3_inch_display_is_found_but_has_no_hud_mode(mods, tmp_path):
  _usb(tmp_path, "1-2", "1cbe", "0123")
  assert mods.hardware.find_cluster_monitor(str(tmp_path)) == {"found": True, "model": "TURZX 12.3", "supported": False}
  _usb(tmp_path, "1-3", "1cbe", "0092")
  assert mods.hardware.find_cluster_monitor(str(tmp_path))["model"] == "TURZX 9.2"


def test_a_missing_usb_tree_reads_as_not_found(mods, tmp_path):
  assert mods.hardware.find_cluster_monitor(str(tmp_path / "missing"))["found"] is False


def test_device_kind(mods):
  kind = mods.hardware.device_kind
  assert kind(lambda: "mici") == "c4"
  assert kind(lambda: "tici") == "c3"
  assert kind(lambda: "tizi") == "c3"
  assert kind(lambda: "pc") == ""

  def broken():
    raise RuntimeError("no hardware")
  assert kind(broken) == ""


def test_the_monitor_set_is_the_custom_cluster_auto_brightness_20_fps(mods):
  assert mods.hardware.CLUSTER_MONITOR_VALUES == {
    "ClusterHud": 1, "ClusterHudDisplayMode": 3, "ClusterHudBrightness": 0, "ClusterHudFps": 20,
  }
  # The values stay inside the settings catalog, so the settings screen shows them as they are.
  catalog = json.loads((Path(__file__).resolve().parents[3] / "carrot_settings.json").read_text())

  def walk(node):
    if isinstance(node, dict):
      if "name" in node and "title" in node:
        yield node
      for value in node.values():
        yield from walk(value)
    elif isinstance(node, list):
      for value in node:
        yield from walk(value)
  by_name = {item["name"]: item for item in walk(catalog)}
  for name, value in mods.hardware.CLUSTER_MONITOR_VALUES.items():
    assert by_name[name]["min"] <= value <= by_name[name]["max"], name


def test_api_apply_cluster_writes_the_set(mods, monkeypatch):
  routes = mods.routes
  written = []
  monkeypatch.setattr(routes, "HAS_PARAMS", True)
  monkeypatch.setattr(routes, "_apply_values_sync", lambda values: written.append(values) or {"applied": values, "failed": {}})
  response = asyncio.run(routes.api_apply_cluster(None))
  assert response.status == 200
  assert written == [mods.hardware.CLUSTER_MONITOR_VALUES]


def test_api_apply_cluster_reports_a_failed_write(mods, monkeypatch):
  routes = mods.routes
  monkeypatch.setattr(routes, "HAS_PARAMS", True)
  monkeypatch.setattr(routes, "_apply_values_sync", lambda values: {"applied": {}, "failed": {"ClusterHud": "x"}})
  assert asyncio.run(routes.api_apply_cluster(None)).status == 500


def test_api_hardware_answers_device_and_monitor(mods, monkeypatch):
  routes = mods.routes
  monkeypatch.setattr(routes, "intro_hardware", lambda: {"device": "c4", "monitor": {"found": True, "model": "TURZX 9.2", "supported": True}})
  response = asyncio.run(routes.api_hardware(None))
  body = json.loads(response.body)
  assert body == {"ok": True, "device": "c4", "monitor": {"found": True, "model": "TURZX 9.2", "supported": True}}
