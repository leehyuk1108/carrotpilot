"""Guards the fields the settings UI now reads straight from the catalogue.

Display units and control kinds used to live in hardcoded tables inside
web/js/pages/setting.js, so adding a parameter meant editing two places and
forgetting one was silent. They are declared per parameter now; these tests
keep the declarations well formed.
"""
import json
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.server.services.settings import (
  build_menu_categories,
  current_vehicle_brand,
  filter_settings_catalog_for_brand,
  group_index,
  with_vehicle_gap_limits,
)

SETTINGS_PATH = Path(__file__).resolve().parents[3] / "carrot_settings.json"
PARAMS_KEYS_PATH = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"

# Mirrors SETTING_DISPLAY_UNIT_TYPES / SETTING_CONTROL_KINDS in setting.js.
KNOWN_DISPLAY_UNITS = {"raw", "speedKph", "distanceCm", "timeSec", "timeMs", "timeMin", "percent", "degree", "volt"}
KNOWN_CONTROL_KINDS = {"toggle", "segmented", "select", "slider"}
KNOWN_RISK_LEVELS = {"high", "medium"}


@pytest.fixture(scope="module")
def settings():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    return json.load(f)


@pytest.fixture(scope="module")
def params(settings):
  return settings["params"]


def test_reverse_side_view_in_canfd_cluster_menu(settings):
  key = "CanfdReverseBvmSide"
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  assert [s["id"] for cat in categories for group in cat["groups"] for s in group["sections"]
          if key in s["items"]] == ["VEH_CANFD"]
  item = by_name[key]
  assert (item["default"], item["min"], item["max"], item["control"]) == (0, 0, 3, "segmented")
  assert item["options"]["ko"] == ["끔", "왼쪽", "오른쪽", "조향각 연동"]


def test_the_catalogue_is_readable_and_populated(params):
  assert len(params) > 100
  assert all(isinstance(p.get("name"), str) and p["name"] for p in params)


def test_sound_volume_auto_sentinel_preserves_existing_defaults_and_engage(params, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import params as service

  by_name = {p["name"]: p for p in params}
  volume = by_name["SoundVolumeAdjust"]
  assert (volume["min"], volume["max"], volume["default"], volume["unit"]) == (-1, 200, 0, 5)
  assert (by_name["SoundVolumeAdjustEngage"]["min"], by_name["SoundVolumeAdjustEngage"]["max"]) == (5, 200)
  assert service.clamp_numeric(-1, volume) == -1
  assert service.clamp_numeric(-10, volume) == -1
  assert service.clamp_numeric(250, volume) == 200

  class IntParams:
    def __init__(self):
      self.values = {}

    def put_int(self, key, value):
      self.values[key] = value

    def get_int(self, key):
      return self.values[key]

    def get(self, key):   # the native get casts INT keys in Python; the web reads with it
      return self.values.get(key)

    def get_type(self, key):
      return "int"

  stored = IntParams()
  monkeypatch.setattr(service, "HAS_PARAMS", True)
  monkeypatch.setattr(service, "Params", lambda: stored)
  monkeypatch.setattr(service, "ParamKeyType", SimpleNamespace(INT="int", BOOL="bool", FLOAT="float"))
  for value in (-1, 0, 5, 100, 200, -1):
    service.set_param_value("SoundVolumeAdjust", value, volume)
    assert stored.values["SoundVolumeAdjust"] == value
    assert service.get_param_value("SoundVolumeAdjust", 100) == value


def test_new_ui_is_default_carrot_live_select_first_in_display(settings):
  _, by_name, _ = group_index(settings)
  toggle = by_name["NewUi"]
  assert (toggle["control"], toggle["min"], toggle["max"], toggle["default"]) == ("select", 0, 3, 1)
  assert all(toggle[key] == "new ui" for key in ("title", "etitle", "ctitle"))
  assert "C4" in toggle["descr"] and "재부팅 없이" in toggle["descr"] and "시계" in toggle["descr"] and "로봇" in toggle["descr"]
  assert toggle["options"]["ko"] == ["0 기본", "1 new ui", "2 시계", "3 로봇"]
  assert all(len(toggle["options"][locale]) == 4 for locale in ("ko", "en", "zh"))
  # INT, not BOOL: a BOOL key would read a stored 2 as OFF.
  assert '{"NewUi", {PERSISTENT, INT, "1"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  categories = build_menu_categories(settings, by_name)
  display = next(category for category in categories if category["id"] == "DISPLAY")
  assert display["groups"][0]["sections"][0]["items"][0] == "NewUi"


def test_traverse_pass_confirmation_is_a_separate_default_off_lane_change_toggle(settings, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import params as service

  name = "TraversePassNudge"
  _, by_name, _ = group_index(settings)
  toggle = by_name[name]
  assert (toggle["control"], toggle["min"], toggle["max"], toggle["default"], toggle["risk"]) == ("toggle", 0, 1, 0, "high")
  assert all(toggle[key] for key in ("title", "descr", "etitle", "edescr", "ctitle", "cdescr"))
  assert '{"TraversePassNudge", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  categories = build_menu_categories(settings, by_name)
  assert [s["id"] for c in categories for g in c["groups"] for s in g["sections"] if name in s["items"]] == ["STEER_LANECHANGE"]
  values = {}
  store = SimpleNamespace(get_type=lambda key: service.ParamKeyType.BOOL, put_bool=values.__setitem__, get_bool=values.get)
  monkeypatch.setattr(service, "Params", lambda: store)
  monkeypatch.setattr(service, "HAS_PARAMS", True)
  monkeypatch.setattr(service, "ParamKeyType", SimpleNamespace(BOOL="bool"))
  for value in (1, 0):
    service.set_param_value(name, value, toggle)
    assert service.get_param_value(name, None) is bool(value)
    assert values == {name: bool(value)}


def test_navigation_set_speed_is_default_off_live_toggle_next_to_cruise_button_mode(settings):
  _, by_name, _ = group_index(settings)
  toggle = by_name['NavigationSetSpeed']
  assert (toggle['control'], toggle['min'], toggle['max'], toggle['default']) == ('toggle', 0, 1, 0)
  assert toggle['risk'] == 'high'
  assert '재부팅 없이' in toggle['descr'] and '다음 SET' in toggle['descr']
  assert all(toggle[key] for key in ('title', 'descr', 'etitle', 'edescr', 'ctitle', 'cdescr'))
  assert '{"NavigationSetSpeed", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding='utf-8')
  categories = build_menu_categories(settings, by_name)
  section = next(section for category in categories for group in category['groups'] for section in group['sections']
                 if 'CruiseButtonMode' in section['items'])
  assert section['items'][section['items'].index('CruiseButtonMode') + 1] == 'NavigationSetSpeed'


@pytest.mark.parametrize("maximum", (3, 4))
def test_gap_cycle_catalog_uses_vehicle_maximum_without_mutating_cache(settings, maximum):
  groups, by_name, groups_list = group_index(settings)
  original = by_name["CruiseGapLevels"]
  data, adapted_groups, adapted_names, _ = with_vehicle_gap_limits((settings, groups, by_name, groups_list), maximum)
  selected = adapted_names["CruiseGapLevels"]
  assert (selected["min"], selected["max"], selected["default"]) == (2, maximum, maximum)
  assert all(len(options) == maximum - 1 for options in selected["options"].values())
  from openpilot.selfdrive.carrot.server.services.params import clamp_numeric
  assert clamp_numeric(4, selected) == maximum
  assert clamp_numeric(1, selected) == 2
  assert next(p for p in data["params"] if p["name"] == "CruiseGapLevels") is selected
  assert next(p for p in adapted_groups[selected["group"]] if p["name"] == "CruiseGapLevels") is selected
  assert (original["max"], original["default"]) == (4, 4)
  assert all(len(options) == 3 for options in original["options"].values())


@pytest.mark.parametrize("maximum,stored,expected", ((3, 4, 3), (4, 4, 4), (3, 2, 2), (4, 3, 3), (3, 0, 3)))
def test_gap_cycle_read_matches_vehicle_limit(monkeypatch, maximum, stored, expected):
  from openpilot.selfdrive.carrot.server.services import params as service
  class FakeParams:
    def get_int(self, key):
      return maximum
  monkeypatch.setattr(service, "HAS_PARAMS", True)
  monkeypatch.setattr(service, "Params", FakeParams)
  monkeypatch.setattr(service, "_read_param_value", lambda params, name, default: stored)
  assert service.get_param_values(["CruiseGapLevels"], {"CruiseGapLevels": maximum}) == {"CruiseGapLevels": expected}


def test_gap_cycle_setting_is_registered_and_in_gap_menu(settings):
  assert '{"CruiseGapLevels", {PERSISTENT, INT, "4"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  groups, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  section = next(section for category in categories for group in category["groups"] for section in group["sections"]
                 if "TFollowGap1" in section["items"])
  assert section["items"].index("CruiseGapLevels") < section["items"].index("TFollowGap1")


def test_rear_camera_hold_uses_meter_values_and_persistent_default(settings, params):
  hold = next(p for p in params if p["name"] == "AutoNaviRearCameraHoldDistance")
  assert (hold["min"], hold["max"], hold["default"], hold["unit"]) == (0, 300, 100, 10)
  assert '"AutoNaviRearCameraHoldDistance", {PERSISTENT, INT, "100"}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  cameras = next(group for group in speed["groups"] if group["id"] == "SPEED_CAMERA")
  assert hold["name"] in cameras["params"]


def test_onnx_vision_toggle_uses_existing_runtime_flag_and_first_steering_section(settings, params):
  by_name = {p["name"]: p for p in params}
  vision = by_name["ShareData"]
  assert (vision["control"], vision["min"], vision["max"], vision["default"]) == ("toggle", 0, 1, 0)
  assert vision["risk"] == "high"
  assert '{"ShareData", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  onnx = steering["groups"][0]
  steer_change = next(group for group in driving["groups"] if group["id"] == "STEER_CHANGE")
  lane_change = next(group for group in steer_change["groups"] if group["id"] == "STEER_LANECHANGE")
  assert onnx["id"] == "STEER_ONNX"
  detail_names = [
    "OnnxBsdEnabled",
    "OnnxLaneThreshold", "OnnxLaneIntervalMs", "OnnxBsdThreshold",
    "OnnxBsdSmoothingMs", "OnnxBsdIntervalMs",
  ]
  assert onnx["params"] == ["ShareData", *detail_names]
  assert "ShareData" not in lane_change["params"]
  for name in detail_names:
    assert by_name[name]["detail_parent"] == "ShareData"
    assert by_name[name]["detail_section"] in ("lane", "bsd")
    assert f'{{"{name}", {{PERSISTENT, INT,' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  bsd_enabled = by_name["OnnxBsdEnabled"]
  assert (bsd_enabled["control"], bsd_enabled["min"], bsd_enabled["max"], bsd_enabled["default"]) == ("toggle", 0, 1, 0)
  for title in ("title", "etitle", "ctitle"):
    assert "ONNX" in vision[title]


def test_obsolete_lead_response_settings_are_removed(settings, params):
  removed = {"JLeadFactor3", "RadarReactionFactor"}
  by_name = {p["name"] for p in params}
  assert removed.isdisjoint(by_name)
  assert all(
    removed.isdisjoint(group.get("params", []))
    for category in settings["menu"]
    for section in category.get("groups", [])
    for group in section.get("groups", [])
  )
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert all(name not in params_keys for name in removed)


def test_automatic_driving_mode_exposes_manual_normal_and_eco_choices(params):
  by_name = {p["name"]: p for p in params}
  automatic = by_name["MyDrivingModeAuto"]
  assert (automatic["min"], automatic["max"], automatic["default"]) == (0, 2, 0)
  assert "1:일반↔안전" in automatic["descr"]
  assert "2:에코↔안전" in automatic["descr"]


def test_longitudinal_comfort_settings_use_driver_facing_language(params):
  by_name = {p["name"]: p for p in params}

  assert "DynamicTFollow" not in by_name

  lead_accel_response = by_name["LeadAccelResponse"]
  assert (lead_accel_response["min"], lead_accel_response["max"], lead_accel_response["default"]) == (0, 5, 0)
  assert lead_accel_response["control"] == "select"
  assert all(lead_accel_response[key].strip() for key in ("descr", "edescr", "cdescr"))
  assert lead_accel_response["options"]["ko"][3] == "3 균형 추종"
  assert lead_accel_response["options"]["ko"][-1] == "5 최대 추종(시험)"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"LeadAccelResponse", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"DynamicTFollow",' not in params_keys

  lane_change = by_name["DynamicTFollowLC"]
  assert lane_change["default"] == 100
  assert "100은 추가 완화 없음" in lane_change["descr"]

  driving_mode = by_name["MyDrivingMode"]
  assert "ComfortBrake" not in driving_mode["descr"]
  assert "멀리서부터 천천히 감속" in driving_mode["descr"]


def test_deceleration_gap_margin_defaults_match_registry(params):
  decel_margin = next(p for p in params if p["name"] == "TFollowDecelBoost")
  assert decel_margin["default"] == 0
  assert "목표 간격" in decel_margin["descr"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"TFollowDecelBoost", {PERSISTENT, INT, "0"}}' in params_keys


def test_longitudinal_pid_defaults_match_registry(params):
  by_name = {p["name"]: p for p in params}
  assert tuple(by_name[name]["default"] for name in (
    "LongTuningKpV", "LongTuningKiV", "LongTuningKf",
  )) == (100, 0, 100)
  for name in ("LongTuningKpV", "LongTuningKiV", "LongTuningKf"):
    assert by_name[name]["hidden_brands"] == ["hyundai", "toyota"]
    assert "Toyota/Lexus" in by_name[name]["edescr"]
    assert "현대·기아·제네시스" in by_name[name]["descr"]
    assert "hidden and ignored" in by_name[name]["edescr"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in (
    ("LongTuningKpV", 100),
    ("LongTuningKiV", 0),
    ("LongTuningKf", 100),
  ):
    assert f'{{"{name}", {{PERSISTENT, INT, "{default}"}}}}' in params_keys


@pytest.mark.parametrize("brand", ["hyundai", "toyota"])
def test_fixed_tuning_catalog_hides_longitudinal_pid_settings(settings, brand):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  hidden = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}

  filtered_groups, filtered_groups_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand,
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}
  menu_names = {
    name
    for category in filtered_categories
    for group in category["groups"]
    for section in group["sections"]
    for name in section["items"]
  }

  # The PID settings plus any other entry hidden for this brand (e.g. the Chevrolet-only ChevroletSteerFF)
  hidden_for_brand = {p["name"] for p in settings["params"] if brand in p.get("hidden_brands", [])}
  assert hidden <= hidden_for_brand
  assert hidden_names == hidden_for_brand
  assert hidden_for_brand.isdisjoint(visible_names)
  assert hidden_for_brand.isdisjoint(menu_names)
  assert hidden.isdisjoint(visible_names)
  assert hidden.isdisjoint(menu_names)
  assert all(
    group["count"] == sum(1 for item in filtered_groups[group["group"]]
                          if not item.get("detail_parent") and not item.get("search_only"))
    for group in filtered_groups_list
  )


def test_other_brands_keep_longitudinal_pid_settings(settings):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, _filtered_groups_list, _filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "gm",
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}

  assert hidden_names == set()
  assert {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"} <= visible_names


@pytest.mark.parametrize("car_name", [
  b"HYUNDAI_IONIQ_5_PE",
  "KIA_EV6",
  "GENESIS_G80_2ND_GEN_FL",
])
def test_vehicle_brand_falls_back_to_hkg_car_name(car_name):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": car_name}.get(name)

  assert current_vehicle_brand(FakeParams()) == "hyundai"


def test_vehicle_brand_does_not_hide_settings_for_other_car_name():
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": "TOYOTA_RAV4"}.get(name)

  assert current_vehicle_brand(FakeParams()) == ""


def comma_hardware(settings):
  """What describes the comma itself, not the car."""
  system = next(category for category in settings["menu"] if category["id"] == "SYSTEM")
  record = next(group for group in system["groups"] if group["id"] == "SYS_RECORD")
  return next(group for group in record["groups"] if group["id"] == "VEH_DEVICE")


def test_c3x_lite_hardware_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  c3x_lite = by_name["HardwareC3xLite"]
  assert (c3x_lite["min"], c3x_lite["max"], c3x_lite["default"]) == (0, 1, 0)
  assert c3x_lite["control"] == "toggle"
  assert c3x_lite["risk"] == "high"

  assert "HardwareC3xLite" in comma_hardware(settings)["params"]


def test_wide_camera_fallback_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  use_wide_camera = by_name["UseWideCamera"]
  assert (use_wide_camera["min"], use_wide_camera["max"], use_wide_camera["default"]) == (0, 1, 1)
  assert use_wide_camera["control"] == "toggle"
  assert use_wide_camera["risk"] == "high"
  assert "재부팅" in use_wide_camera["descr"]
  assert "Reboot" in use_wide_camera["edescr"]

  assert "UseWideCamera" in comma_hardware(settings)["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"UseWideCamera", {PERSISTENT, BOOL, "1"}}' in params_keys


def test_driver_monitoring_setting_is_default_on_search_only_and_session_state_is_internal(settings, params):
  by_name = {p["name"]: p for p in params}
  enabled = by_name["DriverMonitoringEnabled"]
  assert (enabled["min"], enabled["max"], enabled["default"]) == (0, 1, 1)
  assert enabled["control"] == "toggle"
  assert enabled["risk"] == "high"
  assert enabled["search_only"] is True
  assert "DM 카메라" in enabled["descr"] and "법규" in enabled["descr"]
  assert "DM camera" in enabled["edescr"] and "laws" in enabled["edescr"]
  assert "DriverMonitoringSessionDisabled" not in by_name

  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  driver_monitoring = next(group for group in vehicle["groups"] if group["id"] == "VEH_DM")
  assert driver_monitoring["params"][:2] == ["DriverMonitoringEnabled", "DriverMonitoringMode"]

  groups, indexed, _ = group_index(settings)
  categories = build_menu_categories(settings, indexed)
  driver_monitoring_view = next(
    group for category in categories for group in category["groups"] if group["id"] == "VEH_DM"
  )
  assert "DriverMonitoringEnabled" in driver_monitoring_view["sections"][0]["items"]
  assert driver_monitoring_view["count"] == sum(
    1 for name in driver_monitoring["params"]
    if not indexed[name].get("detail_parent") and not indexed[name].get("search_only")
  )
  assert enabled in groups[enabled["group"]]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"DriverMonitoringEnabled", {PERSISTENT, BOOL, "1"}}' in params_keys
  assert '{"DriverMonitoringSessionDisabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}}' in params_keys


def test_vehicle_navi_can_control_exposes_route_filter_modes(settings, params):
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviCanControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 3, 0)
  assert control["control"] == "select"
  assert all(len(control["options"][locale]) == 4 for locale in ("ko", "en", "zh"))
  assert control["risk"] == "high"
  assert "calculated route" in control["edescr"]
  assert "VehicleSpeedCameraControlMode" in control["edescr"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  stock_navi = next(group for group in speed["groups"] if group["id"] == "SPEED_VEHICLE_NAVI")
  assert "VehicleNaviCanControl" in stock_navi["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviCanControl", {PERSISTENT, INT, "0"}}' in params_keys


def test_speed_bump_early_release_distance_is_exposed_in_centimeters(settings, params):
  by_name = {p["name"]: p for p in params}
  distance = by_name["AutoNaviSpeedBumpEndDistance"]
  assert (distance["min"], distance["max"], distance["default"], distance["unit"]) == (0, 5000, 200, 10)
  assert distance["display_unit"] == "distanceCm"
  assert distance["risk"] == "high"

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  bump = next(group for group in speed["groups"] if group["id"] == "SPEED_BUMP")
  assert "AutoNaviSpeedBumpEndDistance" in bump["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"AutoNaviSpeedBumpEndDistance", {PERSISTENT, INT, "200"}}' in params_keys


def test_vehicle_navi_school_zone_control_is_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviSchoolZoneControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 1, 0)
  assert control["control"] == "toggle"
  assert control["risk"] == "high"
  assert "PV5에서는 아직 동작하지 않습니다" in control["descr"]
  assert "not yet supported on the PV5" in control["edescr"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  stock_navi = next(group for group in speed["groups"] if group["id"] == "SPEED_VEHICLE_NAVI")
  assert "VehicleNaviSchoolZoneControl" in stock_navi["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviSchoolZoneControl", {PERSISTENT, BOOL, "0"}}' in params_keys


def test_speedcam_decel_cancel_and_section_average_settings_are_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  master, children = "VehicleNaviDecelCancel", ("VehicleNaviDecelCancelBox", "VehicleNaviDecelCancelMobileZone",
                                                 "VehicleNaviDecelCancelBump")
  defaults = {master: 0, "VehicleNaviSectionAvgControl": 0, **{name: 1 for name in children},
              "VehicleNaviDecelCancelUnknown": 0,  # experimental: kind unknown, opt-in
              "VehicleNaviDecelCancelEarlyWarning": 0}  # experimental: wider lead window, opt-in
  for name, default in defaults.items():
    control = by_name[name]
    assert (control["min"], control["max"], control["default"]) == (0, 1, default)
    assert control["control"] == "toggle"
    assert control["risk"] == "high"
  # Per-kind toggles live in the master's detail screen; only the master is opt-in.
  assert not by_name[master].get("detail_parent")
  assert all(by_name[name]["detail_parent"] == master and by_name[name]["group"] == by_name[master]["group"]
             for name in (*children, "VehicleNaviDecelCancelUnknown",
                          "VehicleNaviDecelCancelEarlyWarning"))

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  stock_navi = next(group for group in speed["groups"] if group["id"] == "SPEED_VEHICLE_NAVI")
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in defaults.items():
    assert name in stock_navi["params"]
    assert f'{{"{name}", {{PERSISTENT, BOOL, "{default}"}}}}' in params_keys
  for removed in ("VehicleNaviSkipBoxCamera", "VehicleNaviSkipMobileZone", "VehicleNaviSectionAvgMargin"):
    assert removed not in by_name
    assert removed not in params_keys


def test_vehicle_navi_curve_control_settings_are_removed(settings):
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  curve = next(group for group in speed["groups"] if group["id"] == "SPEED_CURVE")
  assert not any(name.startswith("VehicleNaviCurve") for name in curve["params"])
  # Not offered anywhere. Only the keys the Hyundai carstate reads exist (an unregistered key would stop card).
  assert "VehicleNaviCurve" not in json.dumps(settings) and "VehicleNaviRampCurveControl" not in json.dumps(settings)
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert sorted(re.findall(r'"(VehicleNaviCurve\w*)"', params_keys)) == ["VehicleNaviCurveCtrlEnd", "VehicleNaviCurveSpeedFactor"]


def test_tpms_position_setting_matches_device_support(params):
  by_name = {p["name"]: p for p in params}
  show_tpms = by_name["ShowTpms"]
  assert (show_tpms["min"], show_tpms["max"], show_tpms["default"]) == (0, 3, 1)
  assert "C4(MICI)는 해당 없음" in show_tpms["descr"]
  assert "Not applicable to C4 (MICI)" in show_tpms["edescr"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowTpms", {PERSISTENT, INT, "1"}}' in params_keys


def test_external_hud_brightness_and_orientation_use_catalog_controls(settings, params):
  by_name = {p["name"]: p for p in params}
  brightness = by_name["ClusterHudBrightness"]
  assert (brightness["min"], brightness["max"], brightness["default"]) == (0, 100, 0)
  assert (brightness["auto_value"], brightness["unit"], brightness["display_unit"]) == (0, 5, "percent")
  assert "live_update" not in brightness
  scale = by_name["ClusterHudCameraBrightnessScale"]
  assert (scale["min"], scale["max"], scale["default"], scale["unit"], scale["display_unit"]) == (10, 200, 100, 1, "percent")

  orientation = by_name["ClusterHudOrientation"]
  assert (orientation["min"], orientation["max"], orientation["default"]) == (0, 3, 0)
  assert orientation["control"] == "select"
  assert orientation["descr"].endswith("0: 0도\n1: X\n2: 180도\n3: X")
  assert orientation["options"]["en"] == [
    "0 degrees",
    "Unsupported",
    "180 degrees",
    "Unsupported",
  ]
  panel_layout = by_name["ClusterHudPanelLayout"]
  assert (panel_layout["min"], panel_layout["max"], panel_layout["default"]) == (0, 1, 0)
  assert panel_layout["control"] == "select"
  assert panel_layout["options"]["en"] == [
    "Driving left / info right",
    "Info left / driving right",
  ]
  screen_mode = by_name["ClusterHudScreenMode"]
  assert (screen_mode["min"], screen_mode["max"], screen_mode["default"]) == (-1, 5, 0)
  assert screen_mode["descr"].startswith("-1: 3D 전체화면\n0: 기본(내비/주행 리포트)")
  assert screen_mode["edescr"].startswith("-1: 3D fullscreen\n0: Default (navigation/driving report)")
  assert screen_mode["cdescr"].startswith("-1: 3D全屏\n0: 默认(导航/驾驶报告)")

  external = next(category for category in settings["menu"] if category["id"] == "EXTERNAL")
  hud = next(group for group in external["groups"] if group["id"] == "DISP_HUD")
  basic = next(group for group in hud["groups"] if group["id"] == "HUD_BASIC")
  screen = next(group for group in hud["groups"] if group["id"] == "HUD_SCREEN")
  assert basic["params"][:9] == [
    "ClusterHud",
    "ClusterHudOutput",
    "ClusterHudBrightness",
    "ClusterHudBrightnessSource",
    "ClusterHudCameraBrightnessScale",
    "ClusterHudVehicleBrightnessScale",
    "ClusterHudAutoBrightnessMin",
    "ClusterHudAutoBrightnessMax",
    "ClusterHudOrientation",
  ]
  assert screen["params"] == [
    "ClusterHudDisplayMode",
    "ClusterScreenPreview",
    "ClusterHudScreenMode",
    "ClusterHudPanelLayout",
    "ClusterHudCameraViewMode",
    "ClusterHudBlinkerWindow",
    "ClusterHudSportGas",
    "ShowCameraWithCluster",
  ]
  performance = next(group for group in hud["groups"] if group["id"] == "HUD_PERF")
  assert performance["params"] == ["ClusterHudFps", "ClusterHudEncoder", "ClusterHudDebug"]
  camera_view = by_name["ClusterHudCameraViewMode"]
  assert (camera_view["min"], camera_view["max"], camera_view["default"]) == (0, 4, 0)
  assert camera_view["control"] == "select"
  assert camera_view["options"]["ko"][2:] == ["일반 카메라", "광각 카메라", "속도 자동"]
  assert camera_view["options"]["en"][2:] == ["Narrow camera", "Wide camera", "Speed automatic"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ClusterHudBrightness", {PERSISTENT, INT, "0"}}' in params_keys
  source = by_name["ClusterHudBrightnessSource"]
  assert source["control"] == "select"
  assert source["options"]["ko"] == ["콤마 광각 카메라", "차량 조도센서"]
  categories = build_menu_categories(settings, by_name)
  rendered = next(section for category in categories for group in category["groups"]
                  for section in group["sections"] if section["id"] == "HUD_BASIC")
  assert rendered["items"][:9] == basic["params"][:9]
  for name, low, high, default in (
    ("ClusterHudBrightnessSource", 0, 1, 0),
    ("ClusterHudCameraBrightnessScale", 10, 200, 100),
    ("ClusterHudVehicleBrightnessScale", 10, 200, 100),
    ("ClusterHudAutoBrightnessMin", 1, 100, 1),
    ("ClusterHudAutoBrightnessMax", 1, 100, 100),
  ):
    item = by_name[name]
    assert (item["min"], item["max"], item["default"], item["unit"]) == (low, high, default, 1)
    assert f'{{"{name}", {{PERSISTENT, INT, "{default}"}}}}' in params_keys
    if item is not source:
      assert item["display_unit"] == "percent"
  assert '{"ClusterHudBrightnessScale", {PERSISTENT, INT, "100"}}' in params_keys
  assert '{"ClusterHudOrientation", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudPanelLayout", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudDisplayMode", {PERSISTENT, INT, "1"}}' in params_keys
  display_mode = by_name["ClusterHudDisplayMode"]
  assert (display_mode["min"], display_mode["max"], display_mode["default"], display_mode["control"]) == (0, 6, 1, "select")
  for lang, hlv in (("ko", "HLV 클러스터"), ("en", "HLV cluster"), ("zh", "HLV 仪表")):
    names = display_mode["options"][lang]
    assert len(names) == 7 and names[3] == names[5] == hlv and names[4] == "HLV + AR"
  assert display_mode["option_same_as"] == {"3": 5}           # the custom cluster became the HLV cluster (user, 2026-12-30)
  preview = by_name["ClusterScreenPreview"]
  assert (preview["min"], preview["max"], preview["default"], preview["control"]) == (0, 3, 0, "select")
  assert preview["options"]["ko"] == ["끄기", "환영", "주행 요약", "주차"]
  assert '{"ClusterScreenPreview", {CLEAR_ON_MANAGER_START, INT, "0"}}' in params_keys
  window = by_name["ClusterHudBlinkerWindow"]                  # on at first, in every display mode, for a Jetson alone (user, 2026-12-29)
  assert (window["default"], window["control"]) == (1, "toggle") and '{"ClusterHudBlinkerWindow", {PERSISTENT, BOOL, "1"}}' in params_keys
  assert [one["when"] for one in window["inactive_when"]] == [{"param": "ClusterHudOutput", "ne": 1}] and "젯슨 전용" in window["title"]
  sport = by_name["ClusterHudSportGas"]                       # cluster_sport.gas_percent; floored at first (user, 2026-12-30)
  assert (sport["min"], sport["max"], sport["default"], sport["unit"]) == (40, 90, 90, 5)
  assert '{"ClusterHudSportGas", {PERSISTENT, INT, "90"}}' in params_keys
  assert [one["when"] for one in sport["inactive_when"]] == [{"param": "ClusterHudDisplayMode", "not_in": [3, 4, 5]}]



def test_vehicle_card_slots_are_registered_selects_in_their_own_hud_group(settings, params):
  by_name = {param["name"]: param for param in params}
  names = [f"ClusterHudVehicleSlot{n}" for n in range(1, 5)]
  external = next(category for category in settings["menu"] if category["id"] == "EXTERNAL")
  hud = next(group for group in external["groups"] if group["id"] == "DISP_HUD")
  group_ids = [group["id"] for group in hud["groups"]]
  assert group_ids.index("HUD_VEHICLE") == group_ids.index("HUD_SCREEN") + 1
  assert next(group for group in hud["groups"] if group["id"] == "HUD_VEHICLE")["params"] == names
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name in names:
    assert f'{{"{name}", {{PERSISTENT, INT, "0"}}}}' in params_keys
    slot = by_name[name]
    assert (slot["min"], slot["max"], slot["default"], slot["control"]) == (0, 12, 0, "select")
    for lang in ("ko", "en", "zh"):
      assert len(slot["options"][lang]) == 13, (name, lang)
    assert slot["options"]["ko"][:4] == ["자동", "비움", "배터리 전압", "냉각수 온도"]
    assert slot["options"]["en"][0] == "Auto"
  assert by_name["ClusterHudVehicleSlot1"]["options"] == by_name["ClusterHudVehicleSlot4"]["options"]

def test_cluster_camera_preference_is_with_the_external_hud(settings, params):
  by_name = {p["name"]: p for p in params}
  camera = by_name["ShowCameraWithCluster"]
  assert (camera["min"], camera["max"], camera["default"], camera["unit"]) == (0, 1, 0, 1)
  assert camera["descr"] == "0: 카메라 미표시(기본)\n1: 카메라 영상 표시"
  assert camera["edescr"] == "0: Hide camera (default)\n1: Show camera video"
  assert camera["cdescr"] == "0: 不显示摄像头（默认）\n1: 显示摄像头画面"

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  brightness = next(group for group in display["groups"] if group["id"] == "DISP_BRIGHT")
  assert brightness["params"] == ["NewUi", "ShowModelView", "ShowCustomBrightness"]
  external = next(category for category in settings["menu"] if category["id"] == "EXTERNAL")
  hud = next(group for group in external["groups"] if group["id"] == "DISP_HUD")
  screen = next(group for group in hud["groups"] if group["id"] == "HUD_SCREEN")
  assert "ShowCameraWithCluster" in screen["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowCameraWithCluster", {PERSISTENT, INT, "0"}}' in params_keys


def test_carrot_radar_is_fixed_without_mode_or_sensitivity(settings, params):
  by_name = {p["name"]: p for p in params}
  for removed_name in (
    "RadarLeadModelMode",
    "RadarDPathMode",
    "RadarMotionMode",
    "CarrotRadarMode",
    "CarrotRadarCutInSensitivity",
  ):
    assert removed_name not in by_name
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  parts = next(group for group in vehicle["groups"] if group["id"] == "VEH_AUX")
  radar = next(group for group in parts["groups"] if group["id"] == "VEH_RADAR")
  assert radar["params"] == [
    "EnableRadarTracks",
    "RadarTrackFlip",
    "EnableCornerRadar",
  ]


def menu_params(groups):
  for group in groups:
    yield from group.get("params", [])
    yield from menu_params(group.get("groups", []))


def test_no_setting_is_in_the_menu_twice(settings):
  names = list(menu_params(settings["menu"]))
  assert len(names) == len(set(names))


def test_menu_ids_are_unique(settings):
  def ids(groups):
    for group in groups:
      yield group["id"]
      yield from ids(group.get("groups", []))
  every = list(ids(settings["menu"]))
  assert len(every) == len(set(every))


def test_parameter_names_are_unique(params):
  names = [p["name"] for p in params]
  assert len(names) == len(set(names))


def test_every_declared_display_unit_is_one_the_ui_knows(params):
  declared = {p["name"]: p["display_unit"] for p in params if "display_unit" in p}
  assert declared, "the migration should have left declarations behind"
  unknown = {name: unit for name, unit in declared.items() if unit not in KNOWN_DISPLAY_UNITS}
  assert unknown == {}


def test_every_declared_control_is_one_the_ui_knows(params):
  declared = {p["name"]: p["control"] for p in params if "control" in p}
  assert declared
  unknown = {name: kind for name, kind in declared.items() if kind not in KNOWN_CONTROL_KINDS}
  assert unknown == {}


# "raw" is the absence of a unit, so declaring it only adds noise.
def test_no_parameter_declares_the_empty_unit(params):
  assert [p["name"] for p in params if p.get("display_unit") == "raw"] == []


def test_a_percent_parameter_still_carries_its_unit(params):
  by_name = {p["name"]: p for p in params}
  # The parameter behind the cruise-speed incident; its unit must survive.
  assert by_name["ApplyModelSpeed"]["display_unit"] == "percent"
  assert by_name["TFollowDecelBoost"]["display_unit"] == "percent"


def test_steer_ratio_rate_has_safe_catalog_and_registry_defaults(params):
  by_name = {p["name"]: p for p in params}
  steer_ratio_rate = by_name["SteerRatioRate"]
  assert (steer_ratio_rate["min"], steer_ratio_rate["max"], steer_ratio_rate["default"]) == (30, 200, 80)
  assert steer_ratio_rate["display_unit"] == "percent"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"SteerRatioRate", {PERSISTENT, INT, "80"}}' in params_keys


def test_low_voltage_shutdown_matches_the_code_that_uses_it(params):
  item = next(p for p in params if p["name"] == "LowVoltageShutdown")
  assert (item["min"], item["max"], item["default"], item["unit"]) == (10.5, 12.5, 11.0, 0.1)
  assert (item["display_unit"], item["display_decimals"]) == ("volt", 1)
  assert '{"LowVoltageShutdown", {PERSISTENT, FLOAT, "11.0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  source = (PARAMS_KEYS_PATH.parents[1] / "system/hardware/automatic_shutdown.py").read_text(encoding="utf-8")
  assert "LOW_VOLTAGE_MIN_MV, LOW_VOLTAGE_MAX_MV = 10500, 12500" in source
  assert "LOW_VOLTAGE_MV = 11000 " in source


def test_the_jetson_sleeps_only_when_it_is_told_to(params):
  item = next(p for p in params if p["name"] == "JetsonSleep")
  assert (item["min"], item["max"], item["default"], item["off_value"], item["display_unit"]) == (0, 120, 0, 0, "timeMin")
  assert '{"JetsonSleep", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")


def test_the_jetson_s_fan_matches_the_code_that_uses_it(params):
  item = next(p for p in params if p["name"] == "JetsonFan")
  assert (item["min"], item["max"], item["default"], item["unit"], item["display_unit"]) == (30, 300, 100, 10, "percent")
  root = PARAMS_KEYS_PATH.parents[2]
  assert '{"JetsonFan", {PERSISTENT, INT, "100"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert "'JetsonFan', 100, 30, 300" in (root / "openpilot/selfdrive/modeld/jetlink/fan.py").read_text(encoding="utf-8")
  assert "LOW, HIGH = 30, 300 " in (root / "tools/jetlink/jetson_v3/fan.py").read_text(encoding="utf-8")


def test_control_overrides_land_on_parameters_that_need_them(params):
  by_name = {p["name"]: p for p in params}
  # Range inference would make these sliders, which is why they are pinned.
  assert by_name["ShowPathMode"]["control"] == "select"
  assert by_name["SoundLanguageSetting"]["control"] == "select"


def test_declared_options_cover_every_value_in_range(params):
  """Labels are indexed from `min`, so a short list silently blanks a choice."""
  declared = {p["name"]: p for p in params if "options" in p}
  assert declared

  for name, p in declared.items():
    span = p["max"] - p["min"] + 1
    for language, labels in p["options"].items():
      assert language in {"ko", "en", "zh"}, f"{name}: unexpected language {language}"
      assert isinstance(labels, list), f"{name}.{language} must be a list"
      assert len(labels) == span, f"{name}.{language} has {len(labels)} labels for {span} values"
      assert all(isinstance(label, str) and label for label in labels), f"{name}.{language} has an empty label"


def test_option_labels_exist_in_every_supported_language(params):
  for p in (p for p in params if "options" in p):
    assert set(p["options"]) == {"ko", "en", "zh"}, p["name"]


def test_every_declared_risk_is_one_the_ui_knows(params):
  declared = {p["name"]: p["risk"] for p in params if "risk" in p}
  unknown = {name: level for name, level in declared.items() if level not in KNOWN_RISK_LEVELS}
  assert unknown == {}


def test_the_incident_parameter_is_flagged_risky(params):
  # ApplyModelSpeed at -1 pins cruise to 5 km/h — the parameter this whole
  # effort started from. It stays marked so its warning badge shows.
  by_name = {p["name"]: p for p in params}
  assert by_name["ApplyModelSpeed"].get("risk") == "high"


def test_declared_numeric_bounds_stay_intact(params):
  """The migration rewrote the whole file, so the values it did not touch
  have to be exactly what they were."""
  by_name = {p["name"]: p for p in params}
  assert (by_name["ApplyModelSpeed"]["min"], by_name["ApplyModelSpeed"]["max"]) == (-120, 120)
  assert by_name["ApplyModelSpeed"]["default"] == 0
  assert by_name["TFollowDecelBoost"]["unit"] == 10


def test_every_catalogued_setting_has_a_menu_place(settings, params):
  # The web UI lists settings only through the menu tree; a parameter left out
  # of it is stored and honoured but cannot be seen or changed in the browser
  # (TraversePedalTap shipped that way on 2026-12-13).
  by_name = {p["name"]: p for p in params}
  in_menu = {
    name
    for category in build_menu_categories(settings, by_name)
    for group in category["groups"]
    for section in group["sections"]
    for name in section["items"]
  }
  assert sorted(set(by_name) - in_menu) == []


@pytest.mark.parametrize("brand,shown", [("gm", True), ("hyundai", False), ("toyota", False)])
def test_the_obd_and_esp32_page_only_where_its_settings_apply(settings, brand, shown):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  _groups, _groups_list, filtered_categories, _hidden = filter_settings_catalog_for_brand(groups, groups_list, categories, brand)
  shown_groups = {category["id"]: [group["id"] for group in category["groups"]] for category in filtered_categories}
  # an external HUD, Navdy and the remote work on any car
  assert shown_groups["EXTERNAL"] == [*(["EXTERNAL_DEVICES"] if shown else []), "DISP_HUD", "SYS_NAVI", "SYS_REMOTE"]
  assert all(category["groups"] for category in filtered_categories)


def test_connected_devices_holds_every_obd_and_low_speed_can_setting(settings, params):
  by_name = {p["name"]: p for p in params}
  external = next(c for c in build_menu_categories(settings, by_name) if c["id"] == "EXTERNAL")
  page = external["groups"][0]   # one page for both devices
  assert page["id"] == "EXTERNAL_DEVICES"
  items = [name for section in page["sections"] for name in section["items"]]
  assert items[0] == "ObdControl"   # the web page puts both device panels and the signal test under it
  assert page["sections"][0]["items"] == ["ObdControl"]
  assert sorted(items) == sorted(p["name"] for p in params if p["group"] in ("OBD제어", "로우캔"))


def test_numbered_choices_have_names(params):
  # "0: off, 1: ..." in the description means the numbers are choices, so the list must name them.
  for p in params:
    low, high = p.get("min"), p.get("max")
    if not (isinstance(low, int) and isinstance(high, int) and 1 < high - low <= 9):
      continue
    if all(re.search(rf"(^|\n){value}\s*[:：]", p["descr"]) for value in range(low, high + 1)):
      assert "options" in p, p["name"]
