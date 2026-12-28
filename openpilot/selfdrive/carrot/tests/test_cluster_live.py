from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest


CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_live import (
  LIVE_SERVICES_BASE,
  OpenpilotLiveSource,
  deceleration_source_presentation,
  deceleration_source_display_label,
  live_route_parser,
  standby_state,
)
import cluster_live
from cluster_models import ClusterAlert


@pytest.mark.parametrize(
  ("source", "expected"),
  (
    ("cam", "cam"),
    ("hda", "cam"),
    ("hda_section", "section"),
    ("hda_bump", "bump"),
    ("school", "school"),
    ("route", "route"),
    ("vturn", "vturn"),
    ("model", "model"),
    ("atc", "turn"),
    ("section", "section"),
    ("longsource:c", "longsour"),
    ("custom-source", "custom-s"),
    (None, "apply"),
  ),
)
def test_deceleration_source_display_label(source, expected) -> None:
  assert deceleration_source_display_label(source) == expected


@pytest.mark.parametrize(
  ("desired_source", "expected_label", "expected_mode"),
  (
    ("cam", "cam", 4),
    ("hda", "cam", 3),
    ("hda_section", "section", 3),
    ("hda_bump", "bump", 3),
    ("school", "school", 3),
    ("route", "route", 4),
    ("model", "model", 2),
  ),
)
def test_live_deceleration_override_presents_navigation_origin(desired_source, expected_label, expected_mode) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(activeCarrot=3, desiredSpeed=55.0, desiredSource=desired_source)
  source._service_data = lambda service: carrot_man if service == "carrotMan" else None
  source._service_alive = lambda _service: False
  state = replace(standby_state(), cruise_kph=100, cruise_display_state="engaged")

  decorated = source._with_live_hud_state(state)

  assert decorated.cruise_override_kph == 55.0
  assert decorated.cruise_override_label == expected_label
  assert decorated.cruise_override_color_mode == expected_mode
  assert decorated.cruise_deceleration is None, "a suggested cap alone does not confirm a reduction"


@pytest.fixture
def decel_source(monkeypatch):
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  source._next_egpu_param_read_t = 200.0
  messages = {
    "carState": SimpleNamespace(vCruise=120, gasPressed=False, brakePressed=False),
    "selfdriveState": SimpleNamespace(enabled=True),
    "carControl": SimpleNamespace(longActive=True),
    "longitudinalPlan": SimpleNamespace(cruiseTarget=92),
    "carrotMan": SimpleNamespace(desiredSpeed=93, desiredSource="cam", xSpdLimit=80),
  }
  source._service_data = messages.get
  source.sm = SimpleNamespace(alive=dict.fromkeys(messages, True), valid=dict.fromkeys(messages, True),
                              recv_time=dict.fromkeys(messages, 99.95))
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)
  return source


@pytest.mark.parametrize(("reason", "label"), [
  ("vturn", "VTURN"), ("route", "ROUTE"), ("atc", "TURN"), ("atc2", "TURN"), ("cam:n", "CAM"),
  ("hda", "CAM"), ("hda_section", "SECTION"), ("hda_bump", "BUMP"), ("road", "ROAD"), ("school", "SCHOOL"),
])
def test_cruise_deceleration_uses_planner_speed_and_c4_reason(decel_source, reason, label):
  decel_source._service_data("carrotMan").desiredSource = reason
  state = replace(standby_state(), cruise_kph=120, cruise_display_state="engaged")
  live = decel_source._with_live_hud_state(state)
  assert live.cruise_deceleration == (92, label)
  assert live.cruise_kph == 120 and live.cruise_override_kph == 93


@pytest.mark.parametrize(("service", "field", "value"), [
  ("carState", "gasPressed", True), ("carState", "brakePressed", True), ("carState", "vCruise", 92),
  ("selfdriveState", "enabled", False), ("carControl", "longActive", False),
  ("carrotMan", "desiredSource", "gas"), ("carrotMan", "desiredSource", "unknown"), ("carrotMan", "desiredSpeed", 250),
  ("longitudinalPlan", "cruiseTarget", 120), ("longitudinalPlan", "cruiseTarget", 125),
  ("longitudinalPlan", "cruiseTarget", 60), ("longitudinalPlan", "cruiseTarget", float("nan")),
])
def test_cruise_deceleration_clears_on_override_or_unconfirmed_plan(decel_source, service, field, value):
  state = replace(standby_state(), cruise_kph=120, cruise_display_state="engaged", cruise_deceleration=(92, "CAM"))
  setattr(decel_source._service_data(service), field, value)
  assert decel_source._with_live_hud_state(state).cruise_deceleration is None


def test_cruise_deceleration_clears_stale_or_invalid_inputs(decel_source):
  state = replace(standby_state(), cruise_kph=120, cruise_display_state="engaged")
  for flags in (decel_source.sm.alive, decel_source.sm.valid):
    for service in flags:
      flags[service] = False
      assert decel_source._with_live_hud_state(state).cruise_deceleration is None
      flags[service] = True
  decel_source.sm.recv_time["carrotMan"] = 98.0
  assert decel_source._with_live_hud_state(state).cruise_deceleration is None


def test_cruise_deceleration_bridges_only_brief_same_source_skew(decel_source, monkeypatch):
  state = replace(standby_state(), cruise_kph=120, cruise_display_state="engaged")
  plan = decel_source._service_data("longitudinalPlan")
  carrot = decel_source._service_data("carrotMan")

  def at(t):
    monkeypatch.setattr(cluster_live.time, "monotonic", lambda: t)
    return decel_source._with_live_hud_state(state).cruise_deceleration

  assert at(100.0) == (92, "CAM")
  plan.cruiseTarget, carrot.desiredSpeed = 90, 86
  assert at(100.12) == (90, "CAM")
  assert at(100.21) is None, "an unmatched sample cannot extend its own lifetime"
  carrot.desiredSpeed = 90
  assert at(100.25) == (90, "CAM")
  carrot.desiredSource, carrot.desiredSpeed = "route", 85
  assert at(100.29) is None
  carrot.desiredSource = "cam"
  assert at(100.32) is None, "a source change clears the previous match"


def test_live_hud_reads_active_egpu_param(monkeypatch) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  source.params = SimpleNamespace(get_bool=lambda key: key == "UsbGpuActive")
  source._service_data = lambda _service: None
  source._service_alive = lambda _service: False
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)

  decorated = source._with_live_hud_state(standby_state())

  assert decorated.egpu_active


def test_vehicle_navigation_deceleration_presents_actual_reason() -> None:
  assert deceleration_source_presentation("hda") == ("cam", 3)
  assert deceleration_source_presentation("hda_section") == ("section", 3)
  assert deceleration_source_presentation("hda_bump") == ("bump", 3)
  assert deceleration_source_presentation("school") == ("school", 3)


def test_vehicle_navigation_availability_does_not_force_speed_with_cruise_off() -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(
    activeCarrot=0,
    desiredSpeed=250.0,
    desiredSource="none",
    vehicleNaviActive=True,
    vehicleNaviSpeed=105,
    vehicleNaviAvailable=True,
  )
  source._service_data = lambda service: carrot_man if service == "carrotMan" else None
  source._service_alive = lambda _service: False
  source._service_valid = lambda _service: False

  decorated = source._with_live_hud_state(standby_state())

  assert decorated.cruise_display_state == "off"
  assert decorated.cruise_override_kph is None
  assert decorated.cruise_override_label is None
  assert decorated.cruise_override_color_mode == 0
  assert decorated.vehicle_navi_available


def test_external_navigation_deceleration_presents_actual_reason() -> None:
  assert deceleration_source_presentation("cam") == ("cam", 4)
  assert deceleration_source_presentation("bump") == ("bump", 4)
  assert deceleration_source_presentation("route") == ("route", 4)


@pytest.mark.parametrize(
  ("active_carrot", "desired_source", "legacy_remote", "carrot_navi_connected", "expected"),
  (
    (5, "hda_bump", "", False, False),
    (6, "school", "", False, False),
    (3, "cam", "", False, False),
    (0, "none", "192.168.0.2", False, True),
    (5, "hda_bump", "192.168.0.2", False, True),
    (0, "none", "", True, True),
  ),
)
def test_external_navigation_connection_does_not_follow_speed_control_state(
  active_carrot, desired_source, legacy_remote, carrot_navi_connected, expected,
) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(
    activeCarrot=active_carrot,
    desiredSpeed=55.0,
    desiredSource=desired_source,
    remote=legacy_remote,
  )
  carrot_navi = SimpleNamespace(connected=carrot_navi_connected)
  source._service_data = lambda service: carrot_man if service == "carrotMan" else carrot_navi if service == "carrotNavi" else None
  source._service_alive = lambda service: carrot_navi_connected if service == "carrotNavi" else False
  source._service_valid = lambda service: carrot_navi_connected if service == "carrotNavi" else False

  decorated = source._with_live_hud_state(replace(standby_state(), cruise_kph=100, cruise_display_state="engaged"))

  assert decorated.external_nav_active is expected


@pytest.mark.parametrize(
  ("alive", "valid", "expected"),
  ((True, True, 2), (True, False, None), (False, True, None), (False, False, None)),
)
def test_live_driving_mode_requires_alive_valid_longitudinal_plan(alive, valid, expected) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  source._service_data = lambda _service: None
  source._service_alive = lambda service: alive if service == "longitudinalPlan" else False
  source._service_valid = lambda service: valid if service == "longitudinalPlan" else True

  decorated = source._with_live_hud_state(replace(standby_state(), driving_mode=2))

  assert decorated.driving_mode == expected


def test_live_cluster_avoids_unused_gps_subscriptions_after_trace_removal() -> None:
  assert "livePose" in LIVE_SERVICES_BASE
  assert "gpsLocationExternal" not in LIVE_SERVICES_BASE
  assert "gpsLocation" not in LIVE_SERVICES_BASE


def test_live_cluster_uses_authoritative_recorded_cutin_without_recomputation() -> None:
  parser = live_route_parser()

  def fail_if_called(*_args) -> None:
    raise AssertionError("live cluster must not recompute CUT-IN from liveTracks")

  parser._update_offline_cutin = fail_if_called
  parser._update_live_tracks(SimpleNamespace(points=()), 1.0)

  assert not parser.recompute_cutins


def test_live_onroad_state_is_unknown_until_device_state_is_alive() -> None:
  source = object.__new__(OpenpilotLiveSource)
  device_state = SimpleNamespace(started=False)
  source._service_alive = lambda _service: False
  source._service_data = lambda _service: device_state
  assert source.onroad_state() is None

  source._service_alive = lambda service: service == "deviceState"
  assert source.onroad_state() is False
  device_state.started = True
  assert source.onroad_state() is True


def test_cached_calibration_is_loaded_for_installation_angle() -> None:
  calibration = SimpleNamespace(rpyCalib=(0.0, 0.02, -0.01))
  event = SimpleNamespace(valid=True, liveCalibration=calibration)
  calls = []
  source = object.__new__(OpenpilotLiveSource)
  source.params = SimpleNamespace(get=lambda key: b"calibration" if key == "CalibrationParams" else None)
  source.log = SimpleNamespace(Event=object())
  source.messaging = SimpleNamespace(log_from_bytes=lambda payload, schema: event)
  source.parser = SimpleNamespace(
    _update_live_calibration=lambda value, valid: calls.append((value, valid)),
  )

  source._load_cached_calibration()

  assert calls == [(calibration, True)]


def test_live_alert_reports_selfdrive_timeout_like_device_ui(monkeypatch) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._alert_onroad = True
  source._alert_onroad_started_t = 80.0
  source._selfdrive_seen_onroad = True
  source.sm = SimpleNamespace(recv_time={"selfdriveState": 94.0})
  source._service_updated = lambda _service: False
  source._service_data = lambda _service: SimpleNamespace(enabled=True)
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)

  alert = source._live_cluster_alert(None, True)

  assert alert == ClusterAlert(
    "TAKE CONTROL IMMEDIATELY",
    "System Unresponsive",
    size=3,
    status=2,
    alert_type="clusterSelfdriveTimeout",
  )


def test_live_alert_reports_startup_wait_after_five_seconds(monkeypatch) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._alert_onroad = True
  source._alert_onroad_started_t = 90.0
  source._selfdrive_seen_onroad = False
  source.sm = SimpleNamespace(recv_time={})
  source._service_updated = lambda _service: False
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)

  alert = source._live_cluster_alert(None, True)

  assert alert == ClusterAlert(
    "openpilot Unavailable",
    "Waiting to start",
    size=2,
    status=0,
    alert_type="clusterSelfdriveStartup",
  )


@pytest.mark.parametrize("lamp", ["red", "green", "left", "right", "uturn"])
def test_traffic_signal_in_normal_hud_uses_the_selected_phone_feed(decel_source, lamp):
  source = decel_source
  cm = source._service_data("carrotMan")
  cm.externalNavigationSource, cm.externalNavigationActive = "navdy", True
  source.params_memory = {"TrafficLight": json.dumps({"source": "navdy", "lamp": lamp, "remain": 12, "ts": 99.75})}
  signal = source._with_live_hud_state(standby_state()).nav_signal
  assert signal is not None and signal.lamp == lamp
  assert [signal.remaining(t) for t in (99.0, 100.0, 100.75, 101.75, 102.25)] == [0, 12, 11, 10, 0]
  cm.externalNavigationActive = False
  assert source._with_live_hud_state(standby_state()).nav_signal is None


@pytest.mark.parametrize("data", [
  None, b"{", b"null", b"[]", b"{}" + b" " * 1024, b'{"ts":NaN}', {"ts": 101}, {"ts": 97.5},
  {"lamp": "unknown"}, {"lamp": []}, {"remain": True}, {"remain": 0}, {"remain": 1000}, {"source": "ssinf"},
])
def test_traffic_signal_rejects_invalid_stale_or_unselected_data(decel_source, data):
  cm = decel_source._service_data("carrotMan")
  cm.externalNavigationSource, cm.externalNavigationActive = "navdy", True
  cm.trafficState, cm.leftSec = 2, 7   # Neither a model state nor a sound countdown can substitute for the signal.
  if isinstance(data, dict):
    data = json.dumps(dict({"source": "navdy", "lamp": "green", "remain": 12, "ts": 100}, **data))
  decel_source.params_memory = {"TrafficLight": data}
  assert decel_source._with_live_hud_state(standby_state()).nav_signal is None


def test_network_signal_uses_original_timestamp_and_never_a_held_lamp(decel_source):
  cm = SimpleNamespace(externalNavigationSource="network", externalNavigationActive=True)
  item = SimpleNamespace(visible=True, meta=SimpleNamespace(present=True, receivedMonoTimeNanos=99_000_000_000),
                         leftValid=True, leftOn=True, leftRemainSec=0, uiCounterValid=True, uiCounterRemainSec=8,
                         redValid=True, redOn=False, redRemainSec=32)
  navi = SimpleNamespace(schemaVersion=1, trafficSignal=item)
  decel_source.params_memory = {"TrafficLight": '{"lamp":"green","remain":17,"ts":100}'}
  signal = decel_source._navigation_signal(cm, navi, True, 100.0)
  assert signal.lamp == "left" and signal.remaining(100.0) == 7
  item.redOn = True
  assert decel_source._navigation_signal(cm, navi, True, 100.2).lamp == "red"
  item.visible = False
  assert decel_source._navigation_signal(cm, navi, True, 100.4) is None
  item.visible = True
  decel_source.sm.recv_time["carrotMan"] = 101.6
  assert decel_source._navigation_signal(cm, navi, True, 101.6) is None
  # Legacy network navigation has a separate source-less parameter.
  assert decel_source._navigation_signal(cm, None, False, 101.6).lamp == "green"


def test_traffic_signal_cache_cannot_extend_a_frozen_phase(decel_source):
  cm = SimpleNamespace(externalNavigationSource="navdy", externalNavigationActive=True)
  reads = []

  def read(key):
    reads.append(key)
    return json.dumps({"lamp": "red", "remain": 15, "source": "navdy", "ts": t})
  decel_source.params_memory = SimpleNamespace(get=read)
  for t in (100.0, 100.02, 100.09, 101.1, 102.1, 102.6):
    decel_source.sm.recv_time["carrotMan"] = t
    signal = decel_source._navigation_signal(cm, None, False, t)
    if t < 102.5:
      assert signal.remaining(t) == 15 - int(t - 100)
    else:
      assert signal is None
  assert reads == ["TrafficLight"] * 4


def test_traffic_signal_clears_on_source_loss_or_pause(decel_source):
  cm = SimpleNamespace(externalNavigationSource="navdy", externalNavigationActive=True)
  decel_source.params_memory = {"TrafficLight": '{"source":"navdy","lamp":"green","remain":1,"ts":100}'}
  signal = decel_source._navigation_signal(cm, None, False, 100)
  assert signal.remaining(100.9) == 1 and signal.remaining(101.0) == 0
  decel_source._service_data("longitudinalPlan").signalDetectionSuspended = True
  assert decel_source._navigation_signal(cm, None, False, 100.01) is None
  decel_source._service_data("longitudinalPlan").signalDetectionSuspended = False
  decel_source.sm.valid["carrotMan"] = False
  assert decel_source._navigation_signal(cm, None, False, 100.02) is None
  decel_source.sm.valid["carrotMan"] = True
  decel_source.sm.recv_time["carrotMan"] = 98.0
  assert decel_source._navigation_signal(cm, None, False, 100.03) is None


def test_screen_inputs_take_the_elantras_summed_fuel_and_its_tank():
  def inputs(**care):
    source = object.__new__(OpenpilotLiveSource)
    car_state = SimpleNamespace(gearShifter="park", doorOpen=False, vEgo=0.0, vehicleCare=SimpleNamespace(**care))
    source.sm = SimpleNamespace(alive={"carState": True}, data={"carState": car_state})
    source._service_data = lambda service: car_state
    return source.screen_inputs()

  elantra = inputs(engineValid=False, fuelUsedValid=True, fuelUsedCounter=321, fuelTankLiters=50.0)
  assert elantra["fuel_counter"] == 321 and elantra["tank_l"] == 50.0 and elantra["park"]
  traverse = inputs(engineValid=True, fuelUsedCounter=123, fuelTankLiters=0.0)
  assert traverse["fuel_counter"] == 123 and "tank_l" not in traverse
  assert "fuel_counter" not in inputs(engineValid=False, fuelUsedValid=False, fuelUsedCounter=0)


def test_a_late_device_state_does_not_end_the_drive():
  main = pytest.importorskip("main")
  inputs = main.ClusterScreenInputs()
  frames = []
  inputs.director = SimpleNamespace(update=lambda frame: frames.append(frame))
  onroad = [None, True, None, True, False, None]
  live = SimpleNamespace(onroad_state=lambda: onroad[len(frames)], screen_inputs=lambda: {"ignition_s": 12.5})
  inputs._offroad_values = lambda now: {}
  for _ in onroad:
    inputs.update(live, replace(standby_state(), vehicle_info=None))
  assert [frame.onroad for frame in frames] == [False, True, True, True, False, False]
  assert all(frame.ignition_s == 12.5 for frame in frames)


def test_screen_inputs_take_the_ignition_time():
  source = object.__new__(OpenpilotLiveSource)
  source.sm = SimpleNamespace(alive={"deviceState": True})
  source._service_data = lambda service: SimpleNamespace(startedMonoTime=636_400_000_000)
  assert source.screen_inputs()["ignition_s"] == 636.4
  source._service_data = lambda service: SimpleNamespace(startedMonoTime=0)
  assert "ignition_s" not in source.screen_inputs()


@pytest.mark.parametrize(("told", "expected"), [
  ({}, "off"),                                                                                 # it could not be engaged
  ({"engageable": True}, "ready"),
  ({"enabled": True, "latEnabled": True, "latActive": True}, "on"),
  ({"alwaysLateral": True, "latEnabled": True, "latActive": True}, "on"),                      # Always Lateral alone
  ({"enabled": True, "latEnabled": True}, "ready"),                                            # engaged but too slow to steer
  ({"enabled": True, "latEnabled": True, "standstill": True}, "on"),                           # it only waits
  ({"alwaysLateral": True, "latEnabled": True, "standstill": True}, "on"),
  ({"alwaysLateral": True, "latEnabled": True, "standstill": True, "gear": "P"}, "off"),
  ({"alwaysLateral": True, "standstill": True}, "off"),                                        # switched off for this drive
  ({"enabled": True, "latEnabled": True, "standstill": True, "steerFaultPermanent": True}, "ready"),
])
def test_the_steering_wheel_tells_whether_openpilot_steers(decel_source, told, expected):
  for service, names in (("selfdriveState", ("enabled", "engageable")), ("carControl", ("latActive",)),
                         ("carState", ("alwaysLateral", "latEnabled", "standstill", "steerFaultTemporary", "steerFaultPermanent", "lateralSensorsNotReady"))):
    for name in names:
      setattr(decel_source._service_data(service), name, told.get(name, False))
  state = replace(standby_state(), gear_text=told.get("gear", "D"))
  assert decel_source._with_live_hud_state(state).steer_assist == expected
  decel_source.sm.alive = dict.fromkeys(decel_source.sm.alive, False)
  assert decel_source._with_live_hud_state(state).steer_assist == "off", "nobody tells"
