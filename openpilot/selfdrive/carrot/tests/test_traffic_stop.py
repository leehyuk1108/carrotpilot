import re
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot import carrot_functions
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner, XState
from openpilot.selfdrive.carrot.traffic_stop import (
  MODEL_LEAD_STOP_OFFSET_M,
  StandingLeadStop,
  TrafficStopModelLeadMatcher,
  get_traffic_stop_distance_adjust,
  get_traffic_stop_obstacle_distance,
  is_traffic_stop_entry_allowed,
  standing_lead_stop_supported,
)


def test_signal_obstacle_is_unmodified_outside_cruise_safe_distance():
  assert get_traffic_stop_obstacle_distance(130.0, 120.0, 0.0) == pytest.approx(130.0)


def test_signal_obstacle_matches_historical_behavior_at_release_distance():
  assert get_traffic_stop_obstacle_distance(50.0, 120.0, 0.0) == pytest.approx(50.0)
  assert get_traffic_stop_obstacle_distance(40.0, 120.0, 0.0) == pytest.approx(40.0)


def test_signal_obstacle_releases_smoothly_between_cruise_and_50m():
  cruise_obstacle = 120.0
  distances = [120.0, 110.0, 100.0, 90.0, 80.0, 70.0, 60.0, 50.0]
  obstacles = [get_traffic_stop_obstacle_distance(distance, cruise_obstacle, 0.0) for distance in distances]

  assert obstacles[0] == pytest.approx(cruise_obstacle)
  assert obstacles[-1] == pytest.approx(50.0)
  assert obstacles == sorted(obstacles, reverse=True)
  for signal_distance, obstacle_distance in zip(distances, obstacles, strict=True):
    assert signal_distance <= obstacle_distance <= cruise_obstacle


def test_signal_obstacle_begins_with_a_small_constraint_and_strengthens_gradually():
  cruise_obstacle = 120.0
  assert get_traffic_stop_obstacle_distance(110.0, cruise_obstacle, 0.0) == pytest.approx(118.5714286)
  assert get_traffic_stop_obstacle_distance(85.0, cruise_obstacle, 0.0) == pytest.approx(102.5)
  assert get_traffic_stop_obstacle_distance(60.0, cruise_obstacle, 0.0) == pytest.approx(68.5714286)


def test_configured_distance_adjust_is_applied_before_release():
  assert get_traffic_stop_obstacle_distance(100.0, 120.0, -2.0) == pytest.approx(113.0857143)
  assert get_traffic_stop_obstacle_distance(1.0, 120.0, -2.0) == 0.0


def model_lead_match_update(matcher, *, stop_distance=50.0, lead_distance=52.0,
                            lead_probability=0.97, lead_velocity=0.1,
                            lead_x_std=2.0, lead_y_std=0.3, lead_v_std=0.2,
                            stop_active=True, allow_confirmation=True,
                            active_lead=False):
  return matcher.update(
    stop_active=stop_active,
    allow_confirmation=allow_confirmation,
    active_lead=active_lead,
    stop_distance=stop_distance,
    lead_probability=lead_probability,
    lead_distance=lead_distance,
    lead_velocity=lead_velocity,
    lead_x_std=lead_x_std,
    lead_y_std=lead_y_std,
    lead_v_std=lead_v_std,
  )


def test_stationary_model_lead_confirms_two_meter_stop_offset_after_five_frames():
  matcher = TrafficStopModelLeadMatcher()

  for _ in range(4):
    assert model_lead_match_update(matcher) == 0.0
  assert model_lead_match_update(matcher) == MODEL_LEAD_STOP_OFFSET_M


def test_stationary_model_lead_offset_latches_until_stop_or_real_lead_takes_over():
  matcher = TrafficStopModelLeadMatcher()
  for _ in range(5):
    model_lead_match_update(matcher)

  assert model_lead_match_update(matcher, lead_probability=0.0) == MODEL_LEAD_STOP_OFFSET_M
  assert model_lead_match_update(matcher, active_lead=True) == 0.0

  for _ in range(5):
    model_lead_match_update(matcher)
  assert model_lead_match_update(matcher, stop_active=False) == 0.0


@pytest.mark.parametrize("invalid_input", [
  {"lead_probability": 0.89},
  {"lead_velocity": 2.1},
  {"lead_distance": 54.0},
  {"lead_x_std": 5.1},
  {"lead_y_std": 0.76},
  {"lead_v_std": 1.51},
  {"lead_x_std": -0.1},
  {"allow_confirmation": False},
])
def test_stationary_model_lead_rejects_uncertain_or_unrelated_candidates(invalid_input):
  matcher = TrafficStopModelLeadMatcher()
  for _ in range(10):
    assert model_lead_match_update(matcher, **invalid_input) == 0.0


def test_model_lead_offset_replaces_signal_adjust_only_for_confirmed_vehicle_stop():
  assert get_traffic_stop_distance_adjust(-1.7, 10.0, 0.0) == pytest.approx(-1.7)
  assert get_traffic_stop_distance_adjust(-1.7, 0.05, 0.0) == pytest.approx(-2.0)
  assert get_traffic_stop_distance_adjust(-1.7, 10.0, MODEL_LEAD_STOP_OFFSET_M) == pytest.approx(2.0)
  assert get_traffic_stop_distance_adjust(-1.7, 0.05, MODEL_LEAD_STOP_OFFSET_M) == pytest.approx(2.0)


def test_elantra_log_geometry_uses_the_two_meter_gap_as_the_virtual_vehicle_position():
  # Near the supplied stop, the planner's remaining stop distance was 5.3 m
  # while the stationary model lead was about 7.2 m away. The ordinary stopped
  # signal adjustment placed the obstacle behind the ego target; +2 m restores
  # the approximate vehicle position and lets the 5.5 m fixed gap do its job.
  stop_distance = 5.3
  cruise_obstacle = 120.0
  ordinary_adjust = get_traffic_stop_distance_adjust(-1.7, 0.05, 0.0)
  vehicle_adjust = get_traffic_stop_distance_adjust(-1.7, 0.05, MODEL_LEAD_STOP_OFFSET_M)

  ordinary_obstacle = get_traffic_stop_obstacle_distance(stop_distance, cruise_obstacle, ordinary_adjust)
  vehicle_obstacle = get_traffic_stop_obstacle_distance(stop_distance, cruise_obstacle, vehicle_adjust)

  assert ordinary_obstacle == pytest.approx(3.3)
  assert vehicle_obstacle == pytest.approx(7.3)
  assert vehicle_obstacle - 5.5 == pytest.approx(1.8)


@pytest.mark.parametrize("steering_angle_deg", [-49.9, -20.0, 0.0, 20.0, 49.9])
def test_traffic_stop_entry_is_allowed_below_50_degrees(steering_angle_deg):
  assert is_traffic_stop_entry_allowed(steering_angle_deg)


@pytest.mark.parametrize("steering_angle_deg", [-50.0, 50.0, -90.0, 90.0])
def test_traffic_stop_entry_is_blocked_at_or_above_50_degrees(steering_angle_deg):
  assert not is_traffic_stop_entry_allowed(steering_angle_deg)


# --- StandingLeadStop: a signal stop is made behind a car standing just past the stop point (GM engine cars)


def standing(rule, *, n=1, stopping=True, red=True, detected=True, v_ego=8.0, stop_x=37.2, lead_x=46.0, lead_v=0.4, lead_prob=0.97,
             radar_v=0.6, radar_d=44.3, track=(True, 8), leads=1, second=None, end=60.0, follow=99.0, keep=10.0):
  """Frames of 50 us each, so nothing is driven. m to the obstacle of a stop 20 m away, with nothing added for the plan."""
  model = NS(position=NS(x=[0.0] * 31 + [stop_x, 99.0]), leadsV3=[NS(prob=lead_prob, x=[lead_x], v=[lead_v])] * leads)
  radar = NS(leadOne=NS(status=detected, vLead=radar_v, dRel=radar_d, radar=track[0], radarTrackId=track[1]),
             leadTwo=NS(status=second is not None, dRel=second))
  far = []
  for _ in range(n):
    rule.update(stopping, red, v_ego, model, radar, end, follow, keep, 5e-5)
    far.append(round(rule.stop_distance(20.0, 0.0, 0.0), 1))
  return far


def drive(rule, v_ego, n=1, stopping=True):
  """Frames of 50 ms with no lead and the model's end far away."""
  model, none = NS(position=NS(x=[90.0] * 33), leadsV3=[]), NS(status=False, dRel=0.0)
  for _ in range(n):
    rule.update(stopping, True, v_ego, model, NS(leadOne=none, leadTwo=none), 90.0, 99.0, 10.0, 0.05)
  return rule.stop_distance(0.0, 0.0, 0.0)


@pytest.mark.parametrize("track", [(True, 8), (False, -1)])  # a car the radar has, and one only the camera sees
def test_a_standing_car_moves_the_stop_after_five_frames(track):
  assert standing(StandingLeadStop(), track=track, n=6) == [20.0] * 4 + [44.3] * 2  # 0000034e 14:23:55, 8.8 m past the model's end


@pytest.mark.parametrize("other", [
  dict(stopping=False), dict(red=False), dict(detected=False), dict(v_ego=4.9), dict(end=8.0 * 0.4 + 15.9),
  dict(radar_d=44.8), dict(radar_d=float("nan")), dict(leads=0),
  dict(lead_prob=0.89), dict(lead_v=1.1), dict(lead_v=-1.1), dict(radar_v=1.1), dict(radar_v=-1.1),
  dict(lead_x=46.3), dict(lead_x=37.1), dict(stop_x=45.0, lead_x=50.1), dict(stop_x=45.0, lead_x=49.0, radar_d=50.1),
  dict(lead_x=float("nan")), dict(stop_x=float("nan")), dict(lead_v=float("nan")), dict(lead_prob=float("nan"))])
def test_a_moving_far_or_uncertain_car_leaves_the_stop_where_it_is(other):
  rule = StandingLeadStop()
  assert set(standing(rule, **other, n=20)) == {20.0}
  standing(rule, n=4)
  assert standing(rule, **other) == [20.0] and standing(rule, n=4) == [20.0] * 4  # one such frame starts over


def test_another_car_is_counted_from_the_start():
  """Codex review AC2: a car seen once was taken for the one confirmed before it, 3.9 m further away."""
  rule = StandingLeadStop()
  assert standing(rule, n=4) + standing(rule, track=(True, 11), n=4) + standing(rule, track=(False, -1), n=4) == [20.0] * 12
  assert standing(rule, n=5, radar_d=41.0)[-1] == 41.0
  assert set(standing(rule, n=20, track=(True, 11))) == {41.0}  # nor does it move a place once taken away from the car
  assert standing(rule, radar_d=39.0) == [39.0] and set(standing(rule, n=20)) == {39.0}


def test_the_plan_never_gets_past_the_place_whatever_it_adds():
  """Codex review AC5: the plan picks its adjustment by its own speed, on the other side of 0.1 m/s."""
  for configured, offset in ((-1.0, 0.0), (-1.5, 0.0), (-3.0, 0.0), (0.0, 0.0), (-1.5, 2.0)):
    rule = StandingLeadStop()
    standing(rule, n=5)
    far = [rule.stop_distance(20.0, configured, offset) + get_traffic_stop_distance_adjust(configured, v, offset) for v in (0.05, 0.15, 8.0)]
    assert max(far) == pytest.approx(44.3, abs=0.01)
    assert rule.stop_distance(60.0, configured, offset) == 60.0  # it is never moved nearer


def test_a_car_without_a_number_is_the_same_one_only_where_it_should_be():
  """Codex review AD2, AE2: a lead only the camera sees has no number, so another one 3.9 m further away was the fifth frame of the first."""
  for track in ((False, -1), (True, 8)):
    rule = StandingLeadStop()
    assert standing(rule, n=4, track=track, radar_d=39.0) + standing(rule, track=track, n=4) == [20.0] * 8
    assert standing(rule, track=track) == [44.3]
    rule = StandingLeadStop()
    assert standing(rule, n=4, track=track, radar_d=42.4) + standing(rule, track=track, n=2) == [20.0] * 4 + [42.4] * 2  # the nearest of the five
  rule = StandingLeadStop()
  model = NS(position=NS(x=[0.0] * 31 + [37.2, 99.0]), leadsV3=[NS(prob=0.97, x=[46.0], v=[0.4])])
  for _ in range(5):  # 45 m/s: a car that stays 44.3 m ahead is driven after, or another one each frame
    lead = NS(status=True, vLead=0.6, dRel=44.3, radar=True, radarTrackId=8)
    rule.update(True, True, 45.0, model, NS(leadOne=lead, leadTwo=NS(status=False, dRel=0.0)), 999.0, 99.0, 10.0, 0.05)
  assert rule.stop_distance(20.0, 0.0, 0.0) == 20.0


@pytest.mark.parametrize("near", [
  dict(radar_d=35.0, track=(True, 11)), dict(second=35.0), dict(radar_d=35.0, v_ego=1.0), dict(radar_d=35.0, radar_v=5.0, lead_v=5.0),
  dict(detected=False, second=35.0, leads=0), dict(radar_d=35.0, lead_prob=0.1, red=False)])
def test_any_car_nearer_than_the_place_brings_it_nearer_for_good(near):
  """Codex review AD1: a nearer car first seen below 3 m/s held the car, and once it was gone the place was the old one."""
  rule = StandingLeadStop()
  assert standing(rule, n=5)[-1] == 44.3
  assert standing(rule, **near) == [35.0] and set(standing(rule, n=20)) == {35.0}


def test_the_place_stays_short_of_the_models_end_as_it_is_now():
  """Codex review AC4, AD3, AE3: the filtered end is 0.4 s behind, 2 m at 5 m/s, and more when the model has just moved it."""
  rule = StandingLeadStop()
  assert standing(rule, n=5, v_ego=5.0, end=30.0, keep=6.5)[-1] == 32.0  # 30.0 - 5.0 * 0.4 - 2.5 + 6.5
  assert standing(rule, n=5, v_ego=5.0, keep=6.5)[-1] == 32.0  # and does not go away again when that end does
  assert standing(rule, v_ego=5.0, end=2.0, keep=6.5) == [20.0]
  rule = StandingLeadStop()
  assert standing(rule, n=5, v_ego=5.0, keep=6.5)[-1] == 41.2  # 37.2 - 2.5 + 6.5
  assert standing(rule, v_ego=5.0, keep=6.5, stop_x=33.0) == [41.2] == standing(rule, v_ego=5.0, keep=6.5)  # a single frame is none
  assert standing(rule, n=2, v_ego=5.0, keep=6.5, stop_x=33.0) == [37.0] * 2  # with the one before, two of three


def test_a_stop_that_needs_firm_braking_is_aimed_shorter():
  """Codex review AD3, AE1: such a stop ends further on than it was aimed at, and one that needs more is not moved at all."""
  far = [standing(StandingLeadStop(), n=5, v_ego=v, stop_x=32.0, lead_x=40.0, radar_d=38.5, keep=6.5)[-1] for v in (7.9, 10.0, 11.2, 11.4)]
  assert far == [36.0, 34.9, 34.1, 20.0]  # 1.0, 1.6, 1.96 and 2.03 m/s^2


def test_a_car_that_has_slowed_is_not_told_to_go_on():
  """Codex review AD1: at 0.4 m/s the plan let the brake go and asked for gas to reach a place 3 m further up."""
  rule = StandingLeadStop()
  standing(rule, n=5)
  assert standing(rule, v_ego=3.0, follow=30.0) == [44.3]
  assert standing(rule, v_ego=2.9, follow=30.0) == [30.0] == standing(rule, v_ego=2.9)


def test_the_place_is_driven_down_and_not_taken_again_in_this_stop():
  rule = StandingLeadStop()
  standing(rule, n=5)
  for n in range(1, 120):
    assert drive(rule, 8.0) == pytest.approx(max(44.3 - 0.4 * n, 0.0), abs=0.01)
  assert set(standing(rule, n=20)) == {20.0}
  drive(rule, 10.0, stopping=False)
  assert standing(rule, n=5)[-1] == 44.3
  assert set(standing(rule, stopping=False)) == {20.0} == set(standing(rule, detected=False))  # another stop knows nothing of it


@pytest.mark.parametrize("car, op_long, supported", [
  ("CHEVROLET_TRAVERSE", True, True), ("CHEVROLET_TRAILBLAZER", True, True), ("CHEVROLET_TRAVERSE", False, False),
  ("CADILLAC_CT6_ACC", True, True), ("CHEVROLET_BOLT_EUV", True, False), ("CHEVROLET_VOLT_2019", True, False), ("CHEVROLET_BOLT_CC", True, False),
  ("KIA_EV6", True, False)])
def test_only_gm_engine_cars_move_the_stop(car, op_long, supported):
  assert standing_lead_stop_supported(NS(carFingerprint=car, openpilotLongitudinalControl=op_long)) == supported


@pytest.fixture
def planner(monkeypatch):
  """The real CarrotPlanner on default settings, fed one plan frame at a time."""
  keys = (Path(carrot_functions.__file__).resolve().parents[2] / "common/params_keys.h").read_text(encoding="utf-8")
  defaults = dict(re.findall(r'\{"(\w+)",\s*\{[^,}]+,\s*\w+,\s*"([^"]*)"', keys))

  def number(key, *args):
    return float(defaults.get(key) or 0)
  params = NS(get=lambda key, *a, **k: defaults.get(key), get_float=number, get_int=lambda key, *a: int(number(key)),
              get_bool=lambda key, *a: defaults.get(key) == "1")
  monkeypatch.setattr(carrot_functions, "Params", lambda *a: params)
  monkeypatch.setattr(CarrotPlanner, "_update_driving_mode", lambda self, sm: None)
  monkeypatch.setattr(CarrotPlanner, "_update_model_desire", lambda self, sm: None)
  monkeypatch.setattr(CarrotPlanner, "_update_carrot_man", lambda self, sm, v, v_cruise: (v_cruise, False))
  monkeypatch.setattr("openpilot.selfdrive.carrot.signal_road_policy.signal_detection_suspended", lambda sm: False)

  def make(car="CHEVROLET_TRAVERSE"):
    value = CarrotPlanner(CP=NS(carFingerprint=car, openpilotLongitudinalControl=True, brand="gm"))
    value.start_guard = value.signal_assist = value.stop_prepare = None
    return value
  return make


def frame(planner, *, v=8.0, stop_x=36.8, lead_x=44.0, lead_v=0.4, prob=0.97, lead=True, radar_v=0.6, radar_d=None, gas=False, a=0.0, steer=0.0,
          v_end=0.0, track=8, n=1):
  model_lead = NS(x=[lead_x] * 6, v=[lead_v] * 6, prob=prob, xStd=[2.0] * 6, yStd=[0.3] * 6, vStd=[0.3] * 6)
  one = NS(status=lead, dRel=(lead_x - 1.52 if radar_d is None else radar_d) if lead else 0.0, vRel=radar_v - v, vLead=radar_v if lead else 0.0,
           radar=lead and track >= 0, radarTrackId=track if lead else -1)
  sm = dict(
    carState=NS(vCluRatio=1.0, vEgo=v, aEgo=a, vEgoCluster=v, brakePressed=False, gasPressed=gas, leftBlinker=False,
                rightBlinker=False, steeringAngleDeg=steer, softHoldActive=0, standstill=v < 0.1),
    radarState=NS(leadOne=one, leadTwo=NS(status=False)), selfdriveState=NS(personality=0),
    modelV2=NS(position=NS(x=np.linspace(0.0, stop_x, 33), y=np.zeros(33)), velocity=NS(x=np.linspace(v, v_end, 33)),
               leadsV3=[model_lead]))
  states = []
  for _ in range(n):
    planner.update(sm, 50.0, "acc")
    states.append(planner.xState)
  return states


STATE = ("xState", "trafficState", "mode", "actual_stop_distance", "trafficStopModelLeadOffset", "stopping_count", "traffic_starting_count",
         "fakeCruiseDistance", "comfort_brake", "signal_green_active")


class Pair:
  """The planner beside the one without the rule, on the same frames: the same states, and a stop that is never nearer."""

  def __init__(self, make):
    self.p, self.never = make(), make()
    self.never._standing_lead_stop = None
    self.moved, self.place, self.ends = 0, None, []

  def obstacle(self, p, v):
    return p.stop_dist + get_traffic_stop_distance_adjust(p.trafficStopDistanceAdjust, v, p.trafficStopModelLeadOffset)

  def frame(self, *, v=8.0, n=1, **kw):
    end = kw.get("stop_x", 36.8) * 31 / 32  # the model's end is not its last point
    near = kw.get("radar_d", kw.get("lead_x", 44.0) - 1.52) if kw.get("lead", True) else np.inf
    for _ in range(n):
      self.ends = [*self.ends[-2:], end]
      state = frame(self.p, v=v, **kw)[0]
      frame(self.never, v=v, **kw)
      assert all(getattr(self.p, key) == getattr(self.never, key) for key in STATE)
      assert self.p.stop_dist >= self.never.stop_dist and self.p.v_cruise >= self.never.v_cruise
      if self.place is not None:
        self.place = min(self.place - 0.05 * v, near)
      if self.p.stop_dist > self.never.stop_dist:
        self.moved += 1
        assert state in (XState.e2eStop, XState.e2eStopped) and self.p.trafficState != carrot_functions.TrafficState.off
        place = self.obstacle(self.p, v)
        # the car stops short of the model's end, also of one just moved nearer
        assert place <= min(self.p.xStop - 0.4 * v, float(np.median(self.ends)) - 0.05 * v) + self.p.stop_distance - StandingLeadStop.END_MARGIN + 1e-6
        assert place <= near + 1e-6 and (self.place is None or place <= self.place + 1e-6)  # and for a place on the road that only comes nearer
        if v < 3.0:  # and is not told to speed up for it
          assert place <= v * v / (2 * self.p.comfort_brake) + self.p.t_follow_last * v + self.p.stop_distance + 1e-6
        self.place = place
      if state not in (XState.e2eStop, XState.e2eStopped):
        self.place = None
    return state


@pytest.fixture
def pair(planner):
  return Pair(planner)


def test_the_planner_stops_behind_the_car_standing_there(pair):
  """0000034e 14:23:52-14:24:04 (2026-12-25): the lead was lost at the red and came back; the car stopped 14.1 m behind."""
  assert pair.frame(lead=False, prob=0.2, n=30) == XState.e2eStop
  pair.frame(n=4)
  assert pair.moved == 0
  assert pair.frame() == XState.e2eStop and pair.moved == 1
  assert pair.obstacle(pair.p, 8.0) > pair.obstacle(pair.never, 8.0)


def approach(pair, lead_at, v=8.0, a=-0.75, frames=300, start=30, **still):
  """Drive up to a car that stands lead_at past the model's end, whose end falls back by a third of what is driven."""
  end = v * v / 1.5
  far = end + lead_at
  pair.frame(v=v, stop_x=end, lead=False, prob=0.2, n=start)
  for n in range(frames):
    v = max(v + a * 0.05, 0.0)
    far -= v * 0.05
    end = max(end - v * 0.05 * 1.05, 0.0)
    yield n, v, end, far


def test_a_lead_lost_on_the_way_leaves_the_stop_behind_where_it_stood(pair):
  last = None
  for n, v, end, far in approach(pair, 7.0):
    pair.frame(v=v, stop_x=end, lead_x=far, lead=n < 60, prob=0.97 if n < 60 else 0.1)
    if n >= 60 and v > 0.1:
      now = pair.obstacle(pair.p, v)
      assert now <= far - 1.52 + 0.01 and (last is None or last - now < 0.75)  # nothing sudden
      last = now
  assert pair.p.xState == XState.e2eStopped and pair.p.v_cruise == 0.0 and pair.moved > 100


def test_a_lead_that_drives_off_at_the_red_is_not_followed(pair):
  """Codex review 2026-12-25 R3: the lead ran the red, and nothing kept the car from following it."""
  for n, v, end, far in approach(pair, 7.0):
    away = max(n - 60, 0) * 0.05
    pair.frame(v=v, stop_x=end, lead_x=far + away * away, lead_v=2 * away, radar_v=2 * away)
    assert pair.p.xState in (XState.e2eStop, XState.e2eStopped) and pair.p.stop_dist < 1000.0
    if n > 5:
      assert pair.obstacle(pair.p, v) <= far - 1.52 + 0.3  # where it stood, with what it moved while it hardly did


def test_a_nearer_car_seen_late_and_lost_again_keeps_the_stop(pair):
  """Codex review AD1: below 3 m/s a second car stood 3.4 m nearer, and as it was lost the obstacle went 2.4 m away."""
  last = np.inf
  for k in range(-30, 170):
    t = 0.05 * k
    v = 6.0 if k < 0 else 6.0 - t if t < 5.38 else 0.62 - 0.115 * (t - 5.38)
    x = 6.8 + (36.0 - 0.62 ** 2) / 2 - 6.0 * t if k < 0 else 6.8 + (v * v - 0.62 ** 2) / 2 if t < 5.38 else 6.8 - (0.62 + v) * (t - 5.38) / 2
    lead = 0 <= k < 129
    pair.frame(v=v, a=0.0 if k < 0 else -1.0 if t < 5.38 else -0.115, stop_x=x * 32 / 31, lead_x=x + (8.0 if k < 80 else 4.6), lead_v=0.0, radar_v=0.0,
               lead=lead, prob=0.97 if lead else 0.1, track=8 if k < 80 else 11)
    if k >= 80 and v > 0.1:
      now = pair.obstacle(pair.p, v)
      assert now <= min(last, x + 4.6 - 1.52) + 1e-6 or now == pair.obstacle(pair.never, v)
      last = now
  assert pair.moved > 50


@pytest.mark.parametrize("v, decel", [(3.6, 2.05), (4.9, 1.0), (5.5, 2.5), (6.0, 3.0)])
def test_a_stop_almost_made_or_braked_hard_is_left_alone(pair, v, decel):
  """Codex review AE1: at 3.1 m/s and 2.5 m before the end the plan let the brake go for a car just confirmed, and ended 0.3 m further on."""
  end = v * v / (2 * decel)
  for k in range(-30, 80):
    if k >= 0:
      v = max(v - decel * 0.05, 0.0)
      end -= v * 0.05
    pair.frame(v=v, a=-decel if k >= 0 else 0.0, stop_x=max(end - min(k, 0) * 0.05 * v, 0.0) * 32 / 31, lead_x=end + 8.5, lead_v=0.0, radar_v=0.0,
               lead=0 <= k < 10, prob=0.97 if 0 <= k < 10 else 0.1)
  assert pair.moved == 0


def test_the_two_metre_rule_and_the_green_are_as_before(pair):
  pair.frame(lead=False, prob=0.2, n=30)
  assert pair.frame(n=10) == XState.e2eStop and pair.moved
  assert pair.frame(lead_x=39.0, n=20) == XState.lead and pair.p.stop_dist == 1000.0
  pair.frame(lead=False, prob=0.2, n=30)
  assert pair.p._standing_lead_stop._place is None
  assert pair.frame(n=10) == XState.e2eStop
  assert pair.frame(v=8.0, stop_x=120.0, v_end=12.0, n=20) == XState.lead and pair.p._standing_lead_stop._place is None


def test_a_stop_already_made_stays_made(pair):
  pair.frame(stop_x=30.0, lead=False, prob=0.2, n=30)
  assert pair.frame(v=0.0, stop_x=1.0, lead=False, prob=0.2, n=40) == XState.e2eStopped
  assert pair.frame(v=0.0, stop_x=1.0, lead_x=8.0, n=40) == XState.e2eStopped and pair.moved == 0 and pair.p.v_cruise == 0.0


def test_the_drivers_own_stop_is_not_moved(pair):
  pair.frame(lead=False, prob=0.2, n=30)
  pair.p.user_stop_distance = pair.never.user_stop_distance = 12.0
  pair.frame(n=10)
  assert pair.moved == 0 and pair.p.stop_dist < 12.0


def test_electric_cars_keep_their_signal_stop(planner):
  p = planner("CHEVROLET_BOLT_EUV")
  assert p._standing_lead_stop is None
  frame(p, lead=False, prob=0.2, n=30)
  assert set(frame(p, n=40)) == {XState.e2eStop} and p.stop_dist < 36.8


def test_what_fourteen_reviews_found_leaves_no_nearer_stop(pair):
  """Codex review AB1: the lead moves off while the model's end comes nearer for a second and goes back."""
  away = 0.0
  for k in range(-30, 115):
    t = 0.05 * k
    x = 18 - 6 * t + 0.5 * max(0.0, t) ** 2
    end = x + min(1.5, 0.25 * max(0, min(k - 5, 19 - k))) - min(6.0, 0.35 * max(0, min(k - 19, 59 - k)))
    u, seen = min(3.0, max(0.0, (k - 17) * 0.1)), 0 <= k < 75
    pair.frame(v=6 - max(0.0, t), a=-1.0 if k >= 0 else 0.0, stop_x=end, lead_x=x + 5.8 + away, lead=seen, prob=0.97 if seen else 0.1,
               lead_v=u, radar_v=u)
    away += 0.05 * u


def test_a_red_seen_again_far_away_is_no_nearer(pair):
  """Codex review AB2: nearly stopped, off again, the lead lost, the light not seen for a second, then a red far away."""
  def speed(k):
    return min(2.0, max(0.25, 2.0 - 0.0125 * k)) if k <= 146 else min(3.0, 0.25 + 0.05 * (k - 146))
  x, away, passed = 9.2, 0.0, 0.0
  for k in range(-30, 223):
    v = speed(k)
    a = (speed(k + 1) - v) / 0.05
    u = min(2.0, max(0.0, (k - 140) * 0.08))
    lead = 9.2 - 0.1 * k if k < 0 else x + 7.5 + away
    end, last = (lead if k < 0 else x), 0.0
    if 130 <= k < 135:
      end = 30.0
    if 161 <= k < 191:
      end, last = 20.0 + 5 * v, min(4.7, v + 1.85)
    if k >= 191:
      end = 26.0 - passed
    seen = 0 <= k < 130 or 135 <= k < 160
    pair.frame(v=v, a=a, stop_x=end, v_end=last, lead_x=lead, lead=seen, prob=0.97 if seen else 0.1, lead_v=u, radar_v=u)
    if k >= 0:
      x -= v * 0.05 + 0.5 * a * 0.05 ** 2
      away += 0.05 * u
    if k >= 191:
      passed += v * 0.05 + 0.5 * a * 0.05 ** 2


def test_a_slow_car_at_the_red_does_not_pull_the_stop_along(pair):
  """Codex review AC1: a car creeping on at up to 1 m/s, with the model's end behind it, counted as standing at every new place."""
  pair.frame(v=6.0, stop_x=24.0, lead=False, prob=0.2, n=30)
  went = 0.0
  for n in range(400):
    v = max(6.0 - 0.05 * n, 0.8)
    far = 24.0 + 8.0 + 0.8 * 0.05 * n - went
    pair.frame(v=v, stop_x=max(far - 8.0, 0.0), lead_x=far, lead_v=0.8, radar_v=0.8)
    if n > 5:
      assert pair.obstacle(pair.p, v) <= max(32.0 - 1.52 + 0.2 - went, pair.obstacle(pair.never, v))  # where it was first seen
    went += v * 0.05
  assert pair.moved and went > 25.0


@pytest.mark.parametrize("v, end, gap, tracks", [
  (0.8, 4.0, 8.0, [8] * 250), (0.6, 3.0, 5.0, [8] * 5 + [11]), (0.6, 3.0, 5.0, [8] * 4 + [11]), (1.0, 6.0, 4.1, [-1] * 5)])
def test_nothing_is_moved_once_the_car_is_nearly_there(pair, v, end, gap, tracks):
  """Codex review AC1-AC3: at walking speed the brake was let go again, for a car seen once or no longer there."""
  pair.frame(v=v, stop_x=end + 1.5 * v, lead=False, prob=0.1, n=30)
  for n, track in enumerate(tracks + [None] * 60):
    x = max(end - (0.0 if len(tracks) > 99 else v * 0.05 * n), 0.0)
    pair.frame(v=v, stop_x=x, lead_x=x + gap, lead_v=0.0, radar_v=0.0, radar_d=x + gap - 1.52 + (3.9 if track == 11 else 0.0),
               lead=track is not None, prob=0.1 if track is None else 0.97, track=track or 0)
  assert pair.moved == 0


@pytest.mark.parametrize("seed", range(6))
def test_any_red_is_as_without_the_rule_and_never_nearer(planner, seed):
  """Ends that jump, reds and leads that come and go, cars that creep or drive off: Pair checks every frame."""
  rng, moved = np.random.default_rng(seed), 0
  for _ in range(48):
    pair = Pair(planner)
    v, a = float(rng.uniform(4.0, 14.0)), 0.0
    end = float(v * v / rng.uniform(0.8, 2.5) + 3.0)
    far, lead_v = end + float(rng.uniform(1.0, 9.0)), 0.0
    lead = seen = False
    jump = off = 0
    for n in range(260):
      if n == 30 or (n > 60 and rng.random() < 0.02):
        lead = not lead
      if rng.random() < 0.01:
        jump, wrong = int(rng.integers(1, 9)), float(rng.choice([0.0, 5.0, 12.0, 30.0, 60.0, 160.0]))
      if rng.random() < 0.01:
        off = int(rng.integers(1, 30))
      if rng.random() < 0.01:
        a = float(rng.uniform(-2.5, 1.0))
      if rng.random() < 0.02:
        lead_v = float(rng.choice([0.0, 0.0, 0.8, 3.0]))
      seen = lead and rng.random() > 0.03
      pair.frame(v=v, a=a, stop_x=wrong if jump else max(end, 0.0), v_end=v + 3.0 if off else 0.0, lead_x=max(far, 2.0), lead=bool(seen),
                 prob=0.97 if seen else 0.1, lead_v=lead_v, radar_v=lead_v, gas=bool(rng.random() < 0.002), steer=float(rng.choice([0.0, 0.0, 0.0, 55.0])))
      jump, off = max(jump - 1, 0), max(off - 1, 0)
      v = max(v + (a if n > 20 else 0.0) * 0.05, 0.0)
      end -= v * 0.05 * float(rng.uniform(0.9, 1.2))
      far += (lead_v - v) * 0.05
    moved += pair.moved
  assert moved
