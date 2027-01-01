from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state


@pytest.fixture
def navigation_update(monkeypatch):
  return _navigation_update(monkeypatch)


def _navigation_update(monkeypatch, **overrides):
  values = {"AutoNaviSpeedBumpSpeed": 22, "AutoNaviSpeedBumpTime": 5,
            "AutoNaviSpeedBumpEndDistance": 600, "AutoNaviSpeedCtrlMode": 2,
            "AutoNaviSpeedCtrlEnd": 10, "AutoNaviSpeedDecelRate": 135,
            "AutoNaviRearCameraHoldDistance": 100,
            "AutoNaviSpeedSafetyFactor": 100, "AutoNaviCountDownMode": 2,
            "VehicleNaviCanControl": 1, "VehicleNaviSchoolZoneControl": 1,
            "VehicleSpeedCameraControlMode": 1, "IsMetric": 1, "AutoRoadSpeedLimitOffset": -1}
  values.update(overrides)

  class Params:
    def __init__(self, *_args):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, "Params", Params)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, "_update_carrot_navi", lambda _sm: False)
  monkeypatch.setattr(serv, "_update_gps", lambda *_args: 0.)
  monkeypatch.setattr(serv, "update_auto_turn", lambda *_args: (250., "none", 250., 0.))
  CS = _car_state(speed_limit=0, distance=0, v_ego=22 / 3.6)
  CS.vehicleNaviActive = CS.vehicleNaviAvailable = True

  class SubMaster(dict):
    alive = {"carState": True, "selfdriveState": True}
    valid = alive.copy()

  sm = SubMaster(carState=CS, selfdriveState=SimpleNamespace(distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, message: sent.update({name: message}))

  def update(distance_traveled=None):
    if distance_traveled is not None:
      sm['selfdriveState'].distanceTraveled = distance_traveled
    serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")
    return sent["carrotMan"].carrotMan

  return serv, CS, update


@pytest.mark.parametrize("sdi_type", (75, 76))
def test_rear_camera_holds_through_pass_and_releases_by_traveled_distance(navigation_update, sdi_type):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = sdi_type, 50, 20
  assert update().desiredSpeed == 50
  result = update(20)
  assert result.xSpdDist == 0  # Countdown ends at the camera, not at hold release.
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
  assert "100m" in result.szSdiDescr
  for _ in range(10):
    assert update(20).desiredSpeed == 50  # Stopping does not consume the hold.
  assert update(119).desiredSpeed == 50
  result = update(120)
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert not serv.rear_camera_events


def test_rear_hold_survives_next_guidance_and_preserves_stronger_limit(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 76, 50, 20
  update()
  update(20)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 80, 1000
  assert update(21).desiredSpeed == 50
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 22, 22, 15
  result = update(22)
  assert (result.desiredSource, result.desiredSpeed) == ("bump", 22)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  assert update(40).desiredSpeed == 50


def test_rear_hold_disconnect_resumes_stock_control(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 75, 50, 20
  update()
  CS.speedLimit, CS.speedLimitDistance = 30, 10
  serv.active_count = 1
  result = update(20)
  assert (result.desiredSource, result.desiredSpeed) == ("hda", 30)
  assert not serv.rear_camera_events


@pytest.mark.parametrize("reset", ("disabled", "off_route", "distance_reset", "session", "no_car_state"))
def test_rear_hold_clears_invalid_or_disabled_tracking(navigation_update, reset):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 75, 50, 20
  update()
  assert serv.rear_camera_events
  serv.xSpdType = -1
  if reset == "disabled":
    serv.autoNaviRearCameraHoldDistance = 0
  elif reset == "off_route":
    serv.carrot_navi_off_route = True
  elif reset == "session":
    serv._reset_carrot_navi_sequences("next-session")
  speed, remaining = serv._rear_camera_speed(None if reset == "no_car_state" else CS, -1 if reset == "distance_reset" else 0)
  assert (speed, remaining) == (250, 0)
  assert not serv.rear_camera_events


def test_rear_hold_does_not_arm_distant_or_front_camera(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  for kind, distance in ((1, 20), (76, 500), (75, 0)):
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = kind, 50, distance
    update()
    assert not serv.rear_camera_events


@pytest.mark.parametrize("stock_source", ("hda", "hda_bump", "hda_section", "school"))
def test_connected_external_without_hazard_never_falls_back_to_stock(navigation_update, stock_source):
  serv, CS, update = navigation_update
  if stock_source == "hda":
    CS.speedLimit, CS.speedLimitDistance = 50, 10
  elif stock_source == "hda_bump":
    CS.speedBumpDistance = 30
  elif stock_source == "hda_section":
    CS.vehicleNaviSectionActive, CS.vehicleNaviSpeed = True, 30
  else:
    CS.schoolZoneActive = True
  serv.active_count = 80
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert not result.vehicleNaviActive
  assert result.xSpdCountDown == 100
  assert result.nRoadLimitSpeed == 30

  serv.active_count = 1  # The existing connection timer expires on this update.
  result = update()
  assert result.desiredSource == stock_source
  assert result.desiredSpeed in (22, 30, 50)
  assert result.leftSec == 100  # Publish an idle beat when changing source.


def test_uploaded_bump_distance_mismatch_uses_external_release_point(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 22, 22, 13
  CS.speedBumpDistance = 30.62
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("bump", 22)
  assert result.xSpdCountDown == 1  # External 13 m, not stock 30.62 m.
  assert update().leftSec == 1

  serv.xSpdDist = 5.5
  CS.speedBumpDistance = 22
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert result.leftSec == 0
  assert not result.vehicleNaviActive


def test_connected_external_camera_wins_over_closer_stock_bump(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 60, 20
  CS.speedBumpDistance = 8
  CS.speedLimit, CS.speedLimitDistance = 50, 10
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 60)
  assert result.xSpdCountDown == 2
  assert result.nRoadLimitSpeed == 30


@pytest.fixture
def camera_pass(monkeypatch):
  """AutoNaviCameraPassHoldTime 2 s, with a clock the test moves."""
  serv, CS, update = _navigation_update(monkeypatch, AutoNaviCameraPassHoldTime=2)
  clock = [100.0]
  serv.camera_hold_clock = lambda: clock[0]
  serv.active_count, serv.active_sdi_count = 80, 200

  def step(distance_traveled=None, dt=0.05, alive=True):
    clock[0] += dt
    if alive:
      serv.active_count, serv.active_sdi_count = 80, 200  # the navigation keeps sending
    return update(distance_traveled)

  return serv, CS, step


def test_camera_cap_is_held_for_the_set_seconds_after_the_countdown_reaches_the_camera(camera_pass):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 40
  assert step(0).desiredSpeed == 50
  result = step(40)
  assert result.xSpdDist == 0  # the countdown still ends at the camera
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
  assert result.szSdiDescr.endswith("2s")
  for i in range(38):  # 1.9 s more, still driving
    assert step(41 + i).desiredSpeed == 50
  result = step(80, dt=0.11)
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert not serv.camera_pass_events


def test_without_the_hold_the_cap_ends_at_the_camera_as_before(monkeypatch):
  serv, CS, update = _navigation_update(monkeypatch)  # AutoNaviCameraPassHoldTime unset: 0
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 40
  assert update(0).desiredSpeed == 50
  assert update(40).desiredSpeed == 200
  assert not serv.camera_pass_events


@pytest.mark.parametrize("next_item", ("dropped", "next_camera", "bump_far"))
def test_a_camera_the_app_drops_short_of_it_is_held_until_the_car_passes_it(camera_pass, next_item):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 8, 50, 30
  step(0)
  step(24)  # the app's last word: 6 m to go (Malibu log 00000096--8)
  if next_item == "dropped":
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  elif next_item == "next_camera":
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 80, 900
  else:
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 22, 22, 400
  result = step(25)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
  assert result.szSdiDescr.endswith("5m")
  for _ in range(100):
    assert step(25).desiredSpeed == 50  # standing short of the camera never ends the hold
  assert step(30).desiredSpeed == 50  # passed: now the 2 s
  clock_steps = [step(31 + i).desiredSpeed for i in range(39)]
  assert clock_steps == [50] * 39
  assert step(80, dt=0.1).desiredSpeed > 50


def test_the_hold_does_not_change_the_approach(monkeypatch):
  def run(hold):
    serv, CS, update = _navigation_update(monkeypatch, AutoNaviCameraPassHoldTime=hold)
    serv.active_count, serv.active_sdi_count = 80, 200
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 300
    out = []
    for d in range(0, 300, 5):
      r = update(d)
      out.append((r.desiredSpeed, r.desiredSource, r.szSdiDescr, r.activeCarrot))
    return out
  assert run(0) == run(2)


def test_a_lower_target_still_wins_during_the_hold(camera_pass):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 20
  step(0)
  assert step(20).desiredSpeed == 50
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 22, 22, 15
  result = step(21)
  assert (result.desiredSource, result.desiredSpeed) == ("bump", 22)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  assert step(22).desiredSpeed == 50  # the hold is still there under it


@pytest.mark.parametrize("kind, distance", ((1, 60), (4, 20), (22, 20), (100, 20), (101, 20)))
def test_far_cameras_sections_bumps_and_reports_do_not_arm(camera_pass, kind, distance):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = kind, 50, distance
  step(0)
  assert not serv.camera_pass_events


@pytest.mark.parametrize("reset", ("disabled", "off_route", "distance_reset", "session", "no_car_state", "speed_ctrl_off"))
def test_the_hold_clears_when_it_can_no_longer_be_trusted(camera_pass, reset):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 20
  step(0)
  assert serv.camera_pass_events
  serv.xSpdType = -1
  if reset == "disabled":
    serv.autoNaviCameraPassHoldTime = 0
  elif reset == "off_route":
    serv.carrot_navi_off_route = True
  elif reset == "session":
    serv._reset_carrot_navi_sequences("next-session")
  elif reset == "speed_ctrl_off":
    serv.autoNaviSpeedCtrlMode = 0
  speed, remaining_m, remaining_s = serv._camera_pass_speed(None if reset == "no_car_state" else CS,
                                                            -1 if reset == "distance_reset" else 0)
  assert (speed, remaining_m, remaining_s) == (250, 0, 0)
  assert not serv.camera_pass_events


def test_disconnecting_the_navigation_drops_the_hold(camera_pass):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 20
  step(0)
  serv.active_count = 1
  serv.xSpdType = -1
  step(20, alive=False)
  result = step(21, alive=False)
  assert not serv.camera_pass_events
  assert result.desiredSpeed != 50


def test_camera_pass_hold_setting_is_declared():
  import json
  from pathlib import Path
  root = Path(carrot_serv.__file__).resolve().parents[2]
  assert '{"AutoNaviCameraPassHoldTime", {PERSISTENT, INT, "2"}},' in (root / "common" / "params_keys.h").read_text()
  settings = json.loads((root / "selfdrive" / "carrot_settings.json").read_text(encoding="utf-8"))
  entry = next(p for p in settings["params"] if p["name"] == "AutoNaviCameraPassHoldTime")
  assert (entry["min"], entry["max"], entry["default"]) == (0, carrot_serv.CAMERA_PASS_MAX_S, 2)
  assert "AutoNaviCameraPassHoldTime" in json.dumps(settings["menus"] if "menus" in settings else settings)


def test_a_later_report_placing_the_camera_farther_moves_the_point(camera_pass):
  # Phone GPS lags: a fresh packet can put the camera farther than the wheel countdown did. The farther point wins,
  # so the car is not taken to have passed a camera the app still places ahead.
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 10
  step(0)  # camera at 10 m
  serv.xSpdDist = 14  # the next packet, counted down 8 m below: 6 m left at 8 m, i.e. the camera at 14 m
  step(8)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  result = step(12)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
  assert result.szSdiDescr.endswith("2m")


def test_a_different_camera_close_behind_does_not_end_the_first_ones_hold(camera_pass):
  # 1 m short of a 50 km/h camera the app moves on to an 80 km/h camera 32 m past it.
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 20
  step(0)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 80, 33 + 19
  result = step(19)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
  assert step(20).desiredSpeed == 50  # passed the first: its 2 s
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0  # the second dropped too: held at 80, not the first's 50
  for i in range(45):
    step(21 + i)
  result = step(70)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 80)


def test_a_correction_back_beyond_the_final_approach_leaves_the_approach_to_the_camera(monkeypatch):
  def run(hold):
    # Ending the slowdown 3 s ahead: at 75 m the camera's own target (51 km/h) is above its limit.
    serv, CS, update = _navigation_update(monkeypatch, AutoNaviCameraPassHoldTime=hold, AutoNaviSpeedCtrlEnd=3)
    serv.active_count, serv.active_sdi_count = 80, 200
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 30, 45
    out = [update(0).desiredSpeed]
    serv.xSpdDist = 75 + 5  # counted down 5 m below: the app now says 75 m
    out.append(update(5).desiredSpeed)
    out.append(update(6).desiredSpeed)
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0  # and drops it out there
    return out, update(7).desiredSpeed
  assert run(2)[0] == run(0)[0]  # reported at 75 m: the camera's own deceleration, not the hold
  assert run(0)[0][1] > 30
  assert run(2)[1] == 30  # dropped out there: the remembered point (45 m) is still held


def test_another_kind_of_camera_reported_beyond_the_approach_keeps_the_first_hold(monkeypatch):
  # 16 m short of a 30 km/h fixed camera the app moves on to a signal-and-speed camera 54 m ahead, whose own
  # target there (slowdown ending 3 s ahead) is about 44 km/h.
  serv, CS, update = _navigation_update(monkeypatch, AutoNaviCameraPassHoldTime=2, AutoNaviSpeedCtrlEnd=3)
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 30, 20
  update(0)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 0, 30, 54 + 4
  result = update(4)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 30)


def test_a_changed_safety_factor_is_the_same_camera_at_the_new_speed(camera_pass):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 30  # factor 100 %
  step(0)
  # the factor goes to 80 % mid-approach: carrot_serv sees the same camera at 40 km/h
  monkey_factor = 0.8
  serv.update_params = lambda: setattr(serv, "autoNaviSpeedSafetyFactor", monkey_factor)
  serv.autoNaviSpeedSafetyFactor = monkey_factor
  serv.xSpdLimit, serv.xSpdDist = 40, 20 + 10
  step(10)
  assert len(serv.camera_pass_events) == 1
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  result = step(15)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 40)


def test_waze_alone_does_not_keep_a_camera_hold(camera_pass):
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 50, 20
  step(0)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  serv.active_count, serv.active_kisa_count = 0, 80  # TMAP gone, Waze still sending
  step(10, alive=False)
  assert not serv.camera_pass_events


@pytest.mark.parametrize("kind", (2, 3))
def test_section_start_and_end_cameras_are_held_too(camera_pass, kind):
  # The section's own hold covers the inside (type 4); its start and end cameras are point cameras like any other.
  serv, CS, step = camera_pass
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = kind, 50, 20
  step(0)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  result = step(20)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
