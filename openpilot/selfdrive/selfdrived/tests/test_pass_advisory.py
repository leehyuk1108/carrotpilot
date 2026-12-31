from types import SimpleNamespace

import pytest

from openpilot.cereal import car, custom, log
from openpilot.selfdrive.selfdrived import pass_advisory as pa
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, AlertSize, AudibleAlert, EmptyAlert, Events, Priority, VisualAlert
from openpilot.selfdrive.selfdrived.state import State, StateMachine


class Scene(dict):
  def __init__(self):
    super().__init__(carState=car.CarState.new_message(), carControl=car.CarControl.new_message(),
                     carParams=car.CarParams.new_message(), modelV2=log.ModelDataV2.new_message(),
                     radarState=log.RadarState.new_message(),
                     driverMonitoringState=log.DriverMonitoringState.new_message(),
                     longitudinalPlan=log.LongitudinalPlan.new_message(), carrotMan=custom.CarrotMan.new_message())
    self.advisory = pa.PassAdvisory(link_status=lambda now: {})
    self.highway = True
    self.seen = dict.fromkeys(self, True)
    self.valid = self.seen.copy()
    self.alive = self.seen.copy()
    self.recv_frame = dict.fromkeys(self, 100)
    self.t = 0
    self["carParams"].carFingerprint = "CHEVROLET_TRAVERSE"
    self.cs = cs = self["carState"]
    cs.gearShifter, cs.vEgo, cs.vCruise = "drive", 24., 110.
    cs.canValid = cs.brakeLightsValid = cs.blindspotApproach.valid = True
    cs.stockLaneMarkings.supported = True
    cs.stockLaneMarkings.left = cs.stockLaneMarkings.right = 0
    self.driver = SimpleNamespace(sm=self, CP=self["carParams"], enabled=True, active=True, state_machine=StateMachine(),
                                  events=Events(), AM=AlertManager())
    self.driver.state_machine.state = State.enabled
    self["carControl"].latActive = self["carControl"].longActive = True
    self["driverMonitoringState"].visionPolicyState.faceDetected = True
    self.meta = m = self["modelV2"].meta
    m.laneWidthLeft = m.laneWidthRight = 3.5
    m.laneChangeAvailableLeft = m.laneChangeAvailableRight = True
    self.plan = plan = self["longitudinalPlan"]
    plan.hasLead, plan.cruiseTarget, plan.signalDetectionSuspended = True, 110., True
    plan.longitudinalPlanSource = "lead0"
    nav = self["carrotMan"]
    nav.desiredSpeed, nav.nRoadLimitSpeed, nav.externalNavigationSource = 250, 110, "network"
    nav.roadLimitSpeedValid = nav.externalNavigationActive = True
    self.radar = self["radarState"]
    lead = self.radar.leadOne
    lead.status = lead.radar = True
    lead.radarTrackId, lead.dRel, lead.vLead = 12, 50., 24.

  def stamp(self, now, lag=None):
    self.recv_time = dict.fromkeys(self, now)
    self.logMonoTime = dict.fromkeys(self, round(now * 1e9))
    if self.highway:
      self["carrotMan"].currentHighwayMonoTime = self.logMonoTime["carrotMan"]
    if lag:
      self.logMonoTime[lag] -= 500000000
    self.radar.liveTracksMonoTime = self.logMonoTime["radarState"]
    self.driver.car_state_time_s = self.logMonoTime["carState"] / 1e9

  def sample(self, *, lag=None, obscured=False):
    now = 100. + self.t / 10
    self.t += 1
    self.stamp(now, lag)
    return self.advisory.update(self.driver, self.cs, now, obscured)

  def tick(self, frame, event=None):
    now = 100. + self.t / 10 + frame / 100
    self.stamp(now)
    d = self.driver
    d.events.clear()
    if event is not None:
      d.events.add(event)
    d.enabled, d.active = d.state_machine.update(d.events)
    self.advisory.add_event(d, self.cs, now)
    alerts = d.events.create_alerts(d.state_machine.current_alert_types, [d.CP, self.cs, self, True, 0, None])
    d.AM.add_many(frame, alerts)
    d.AM.process_alerts(frame, set())
    return d.AM.current_alert

  def silent(self, count):
    assert all(self.sample() is None for _ in range(count))

  def passing(self):
    self.silent(40)
    assert self.sample() == "left"
    self.cs.leftBlinker = True
    self.meta.laneChangeDirection = "left"
    for phase in ("preLaneChange", "laneChangeStarting", "laneChangeFinishing"):
      self.meta.laneChangeState = phase
      assert self.sample(obscured=True) is None
    self.cs.leftBlinker = False
    self.meta.laneChangeState = "off"
    self.meta.laneChangeDirection = "none"
    self.plan.longitudinalPlanSource = "cruise"
    self.radar.leadOne.status = False
    self.silent(1)

  def passed(self, track=12):
    self.passing()
    obj = self.radar.init("leadsRight", 1)[0]
    obj.status = obj.radar = True
    obj.radarTrackId, obj.dRel, obj.vRel = track, 10., -3.
    self.silent(2)
    self.radar.init("leadsRight", 0)
    side = self.cs.blindspotApproach.right
    side.lit, side.state, side.approachKph = True, "receding", -8.
    self.silent(2)
    side.lit, side.state, side.approachKph = False, "none", 0.


@pytest.fixture
def scene(monkeypatch):
  monkeypatch.setattr(pa, "stock_lane_sample_fresh", lambda cs: True)
  return Scene()


def test_two_seconds_no_action_no_repeated_prompt(scene):
  scene.silent(40)
  assert [scene.sample() for _ in range(20)] == ["left"] * 20
  scene.silent(540)
  assert not scene.cs.leftBlinker and scene.meta.laneChangeState == "off"


@pytest.mark.parametrize("service", (*pa.SOURCES, "carState"))
def test_stale_or_invalid_clears_notice(scene, service):
  scene.silent(40)
  assert scene.sample() == "left"
  assert scene.sample(lag=service) is None
  scene.valid[service] = False
  scene.silent(5)


@pytest.mark.parametrize("path,value", [
  ("carParams.carFingerprint", "OTHER"), ("carState.leftBlindspot", True), ("carState.blindspotApproach.left.lit", True),
  ("carState.blindspotApproach.valid", False), ("carState.stockLaneMarkings.left", 1), ("carState.stockLaneMarkings.left", -1),
  ("carState.hazardLights", True), ("carState.gasPressed", True), ("carState.brakePressed", True), ("carState.canTimeout", True),
  ("carState.vEgo", float("nan")), ("carState.vCruise", 255.), ("carState.canValid", False),
  ("carControl.latActive", False), ("carControl.longActive", False), ("driverMonitoringState.visionPolicyState.isDistracted", True),
  ("carrotMan.desiredSpeed", 80), ("carrotMan.xDistToTurn", 500), ("carrotMan.xSpdDist", 600), ("longitudinalPlan.cruiseTarget", 90.),
  ("longitudinalPlan.signalDetectionSuspended", False), ("longitudinalPlan.longitudinalPlanSource", "e2e"),
  ("longitudinalPlan.longitudinalPlanSource", "lead1"), ("longitudinalPlan.hasLead", False),
  ("modelV2.meta.laneChangeBsmAbort", "left"), ("modelV2.meta.laneChangeObstacleLeft", True),
  ("radarState.leadOne.radar", False), ("radarState.radarErrors.radarFault", True), ("radarState.leadOne.vLead", 30.),
])
def test_cancel_on_fault_override_or_ineligible_road(scene, path, value):
  scene.silent(40)
  assert scene.sample() == "left"
  root, *fields, leaf = path.split(".")
  item = scene[root]
  for field in fields:
    item = getattr(item, field)
  setattr(item, leaf, value)
  scene.silent(3)


def test_a_steady_lead_counts_whichever_of_the_two_the_plan_names(scene):
  """2026-12-31 20:32: 90 km/h behind one, the plan its own for 19 % of the time and never for FOLLOW_S."""
  for i in range(40):
    scene.plan.longitudinalPlanSource = "lead0" if i % 10 < 2 else "cruise"
    scene.silent(1)
  scene.plan.longitudinalPlanSource = "cruise"
  assert scene.sample() == "left"


def test_not_before_an_exit_that_only_the_lane_guidance_tells(scene):
  nav, sign = scene["carrotMan"], scene["carrotMan"].laneEstimate.navi
  nav.nTBTTurnType, sign.visible, sign.distanceM = 18, True, 610.
  scene.silent(60)
  sign.visible, scene.meta.navInputCommand, scene.meta.navInputDistance = False, 23, 800.
  scene.silent(60)
  scene.meta.navInputDistance, nav.atcType = 1800., "highway right"
  scene.silent(60)
  nav.atcType = "none"
  scene.silent(40)
  assert scene.sample() == "left"


@pytest.mark.parametrize("lead,accel", [(25.5, 0.), (24., .8)])
def test_on_the_way_to_the_set_speed_the_lead_does_not_hold_us(scene, lead, accel):
  scene.radar.leadOne.vLead, scene.cs.aEgo = lead, accel
  scene.plan.longitudinalPlanSource = "cruise"
  scene.silent(60)
  scene.plan.longitudinalPlanSource = "lead0"
  scene.silent(40)
  assert scene.sample() == "left"


def test_all_left_objects_and_stable_lead(scene):
  obj = scene.radar.init("leadsLeft", 2)[1]
  obj.status, obj.dRel, obj.vLead = True, 100., 22.
  scene.silent(45)
  obj.vLead, obj.dRel = 33., 25.
  scene.silent(45)
  obj.dRel = 100.
  scene.silent(35)
  scene.radar.leadOne.radarTrackId = 13
  scene.silent(40)
  assert scene.sample() == "left"
  assert scene.sample(obscured=True) is None


def test_return_needs_more_than_silence(scene):
  scene.passing()
  scene.silent(650)


def test_other_vehicle_cannot_establish_return(scene):
  scene.passed(track=13)
  scene.silent(200)


def test_return_wait_restarts_then_cancels_immediately(scene):
  scene.passed()
  scene.silent(55)
  scene.cs.rightBlindspot = True
  scene.silent(3)
  scene.cs.rightBlindspot = False
  scene.silent(60)
  assert scene.sample() == "right"
  scene.cs.rightBlinker = True
  scene.silent(30)


def test_right_lane_slow_traffic_and_expiry(scene):
  scene.passed()
  obj = scene.radar.leadRight
  obj.status, obj.dRel, obj.vLead = True, 120., 24.
  scene.silent(100)
  obj.status = False
  scene.silent(60)
  assert [scene.sample() for _ in range(20)] == ["right"] * 20
  scene.silent(50)


def test_no_advice_after_session_change_or_gap(scene):
  scene.passed()
  scene.silent(50)
  scene.t += 10
  scene.silent(120)
  scene = Scene()
  scene.passed()
  scene.silent(50)
  scene.advisory = pa.PassAdvisory(link_status=lambda now: {})
  scene.silent(120)


def test_phone_bridge_needs_current_road_class_camera_and_valid_limit(scene):
  nav = scene["carrotMan"]
  scene.plan.signalDetectionSuspended = False
  nav.externalNavigationSource = "navdy"
  scene.silent(50)
  nav.laneEstimate.leftSource, nav.laneEstimate.laneFromLeft = "camera", 2
  nav.roadLimitSpeedValid = False
  scene.silent(50)
  nav.roadLimitSpeedValid, nav.nRoadLimitSpeed = True, 90
  scene.silent(50)  # lead is already within 10 km/h of the limit
  nav.nRoadLimitSpeed = 100
  scene.highway = False
  nav.currentHighwayMonoTime = 0
  scene.silent(50)
  scene.highway = True
  scene.silent(40)
  assert scene.sample() == "left"
  nav.laneEstimate.agreement = -1
  assert scene.sample() is None


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("fault", ["no_class", "expired", "future", "no_obd", "wrong_source"])
def test_both_proposals_require_current_highway_and_obd(scene, side, fault):
  if side == "right":
    scene.passed()
  nav = scene["carrotMan"]
  nav.routeRoadName = "경부고속도로"
  nav.laneEstimate.navi.roadCategory = 0
  if fault == "no_obd":
    scene.advisory.link_status = lambda now: None
  elif fault == "wrong_source":
    nav.externalNavigationSource = ""
  else:
    scene.highway = False
    nav.currentHighwayMonoTime = {"no_class": 0, "expired": 90_000_000_000, "future": 500_000_000_000}[fault]
  scene.silent(100)


def test_expressway_with_80_limit_can_offer_but_still_requires_speed_gap(scene):
  scene["carrotMan"].nRoadLimitSpeed = 80
  scene.cs.vEgo = 71 / 3.6
  scene.radar.leadOne.vLead = 69 / 3.6
  scene.silent(40)
  assert scene.sample() == "left"
  scene.highway = False
  scene["carrotMan"].currentHighwayMonoTime = 0
  assert scene.sample() is None


def test_unknown_road_and_posted_limit_override_cruise(scene):
  nav = scene["carrotMan"]
  nav.externalNavigationActive = False
  scene.silent(50)
  nav.externalNavigationActive = True
  nav.nRoadLimitSpeed = 80
  scene.silent(50)


def test_camera_change_and_abort_cannot_trigger_return(scene):
  scene.silent(40)
  assert scene.sample() == "left"
  scene.cs.leftBlinker = True
  scene.meta.laneChangeDirection = "left"
  scene.meta.laneChangeState = "laneChangeStarting"
  scene.silent(4)
  scene.meta.laneChangeBsmAbort = "left"
  scene.silent(1)
  assert scene.advisory.phase == "idle"


def test_silent_interval_does_not_preserve_lost_lead(scene):
  scene.silent(40)
  assert [scene.sample() for _ in range(20)] == ["left"] * 20
  scene.radar.leadOne.status = False
  scene.silent(1)
  assert scene.advisory.phase == "idle"


def test_live_schema_timestamps_and_environment():
  from openpilot.selfdrive.car.stock_lane_markings import lane_boottime_ns

  s = Scene()
  s.cs.stockLaneMarkings.sampleMonoTime = lane_boottime_ns()
  s.silent(40)
  s.cs.stockLaneMarkings.sampleMonoTime = lane_boottime_ns()
  assert s.sample() == "left"
  s.cs.stockLaneMarkings.sampleMonoTime = 1
  assert s.sample() is None


@pytest.mark.parametrize("side,title,direction", [("left", "추월 전 확인", "왼쪽"), ("right", "복귀 전 확인", "오른쪽")])
def test_native_event_and_single_chime(scene, side, title, direction):
  from openpilot.selfdrive.ui.soundd import Soundd, sound_list
  import numpy as np

  if side == "left":
    scene.silent(40)
  else:
    scene.passed()
    scene.silent(60)
  sound = Soundd.__new__(Soundd)
  sound.current_alert, sound.current_alert_type = AudibleAlert.none, ""
  sound.current_volume, sound.current_sound_frame = 0.5, 0
  sound.loaded_sounds = {AudibleAlert.prompt: np.ones(480, dtype=np.float32)}
  assert sound_list[AudibleAlert.prompt][:2] == ("prompt.wav", 1)
  key = pa.CHECKS[side]
  assert set(EVENTS[key]) == {ET.WARNING}
  for frame in range(210):
    alert = scene.tick(frame)
    assert scene.driver.state_machine.state == State.enabled
    assert not scene.cs.leftBlinker and not scene.cs.rightBlinker
    if frame < 200:
      assert scene.driver.events.names == [key]
      assert alert.alert_type == pa.CHECK_TYPES[int(side == "right")]
      assert alert.alert_text_1 == title and direction in alert.alert_text_2
      assert alert.alert_size == AlertSize.mid and alert.priority == Priority.LOWEST
      assert alert.visual_alert == VisualAlert.none and alert.audible_alert == AudibleAlert.prompt
      if frame == 0:
        msg = log.Event.new_message()
        msg.onroadEvents = scene.driver.events.to_msg()
        with log.Event.from_bytes(msg.to_bytes()) as parsed:
          event, = parsed.onroadEvents
          assert event.name.raw == key and event.warning and not event.enable
    else:
      assert not scene.driver.events.names and alert is EmptyAlert
    sound.update_alert(alert.audible_alert, alert.alert_type)
    assert bool(sound.get_sound_data(480).any()) == (frame == 0)


@pytest.mark.parametrize("event,expected", [
  (log.OnroadEvent.EventName.laneChangeBlocked, "laneChangeBlocked/warning"),
  (log.OnroadEvent.EventName.driverDistracted1, "driverDistracted1/permanent"),
  (log.OnroadEvent.EventName.laneChangeBsmAbort, "laneChangeBsmAbort/permanent"),
])
def test_native_warning_preempts_without_retrigger(scene, event, expected):
  scene.silent(40)
  assert scene.tick(0).audible_alert == AudibleAlert.prompt
  assert scene.tick(1, event).alert_type == expected
  for frame in range(2, 230):
    assert scene.tick(frame).alert_type not in pa.CHECK_TYPES
    assert not set(pa.CHECKS.values()).intersection(scene.driver.events.names)


def test_immediate_stop_if_bsm_or_control_inactive(scene):
  scene.silent(40)
  assert scene.tick(0).audible_alert == AudibleAlert.prompt
  scene.cs.rightBlindspot = True
  assert scene.tick(1) is EmptyAlert
  scene.cs.rightBlindspot = False
  scene.advisory = pa.PassAdvisory(link_status=lambda now: {})
  scene.silent(40)
  assert scene.tick(0).audible_alert == AudibleAlert.prompt
  scene.driver.state_machine.state = State.disabled
  assert scene.tick(1) is EmptyAlert


def test_a_move_the_model_starts_on_its_own_in_the_same_tick_costs_no_proposal(scene):
  scene.silent(40)
  for frame in range(3):     # the first of these is the tick of the check (test_native_warning_preempts_without_retrigger)
    assert scene.tick(frame, log.OnroadEvent.EventName.modelLaneChange).alert_type == "modelLaneChange/permanent"
    assert scene.advisory.phase == "idle" and scene.advisory.cooldown == 0.
  shown = [scene.tick(frame).alert_type for frame in range(10, 500, 10)]
  assert "overtakeLeftCheck/warning" in shown     # it comes once that move is over
