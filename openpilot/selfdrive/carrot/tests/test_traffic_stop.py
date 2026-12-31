import re
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot import carrot_functions
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner, XState
from openpilot.selfdrive.carrot.traffic_stop import (
  MODEL_LEAD_STOP_OFFSET_M,
  SignalStopLine,
  StandingLeadStop,
  TrafficStopModelLeadMatcher,
  get_traffic_stop_distance_adjust,
  get_traffic_stop_obstacle_distance,
  is_traffic_stop_entry_allowed,
  model_stop_rest,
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


# --- StandingLeadStop: where the car stands that a signal stop comes up behind (GM engine cars)


def standing(rule, *, n=1, stopping=True, red=True, detected=True, v_ego=8.0, stop_x=37.2, lead_x=46.0, lead_v=0.4, lead_prob=0.97,
             radar_v=0.6, radar_d=44.3, track=(True, 8), leads=1, second=None, second_v=0.0, end=60.0):
  """Frames of 50 us each, so nothing is driven. m to the car that stands there, None: none is known."""
  model = NS(position=NS(x=[0.0] * 31 + [stop_x, 99.0]), leadsV3=[NS(prob=lead_prob, x=[lead_x], v=[lead_v])] * leads)
  radar = NS(leadOne=NS(status=detected, vLead=radar_v, dRel=radar_d, radar=track[0], radarTrackId=track[1]),
             leadTwo=NS(status=second is not None, dRel=second, vLead=second_v))
  far = []
  for _ in range(n):
    rule.update(stopping, red, v_ego, model, radar, end, 5e-5)
    far.append(None if rule.place is None else round(rule.place, 1))
  return far


def drive(rule, v_ego, n=1, stopping=True):
  """Frames of 50 ms with no lead and the model's end far away."""
  model, none = NS(position=NS(x=[90.0] * 33), leadsV3=[]), NS(status=False, dRel=0.0)
  for _ in range(n):
    rule.update(stopping, True, v_ego, model, NS(leadOne=none, leadTwo=none), 90.0, 0.05)
  return rule.place


@pytest.mark.parametrize("track", [(True, 8), (False, -1)])  # a car the radar has, and one only the camera sees
def test_a_standing_car_is_known_after_five_frames(track):
  assert standing(StandingLeadStop(), track=track, n=6) == [None] * 4 + [44.3] * 2  # 0000034e 14:23:55, 8.8 m past the model's end
  # 0000036e 13:29:58: 13 m past it, which was too far to count until 2026-12-30
  assert standing(StandingLeadStop(), track=track, stop_x=31.0, n=6) == [None] * 4 + [44.3] * 2


@pytest.mark.parametrize("other", [
  dict(stopping=False), dict(red=False), dict(detected=False), dict(v_ego=4.9), dict(end=8.0 * 0.4 + 15.9),
  dict(radar_d=float("nan")), dict(leads=0),
  dict(lead_prob=0.89), dict(lead_v=1.1), dict(lead_v=-1.1), dict(radar_v=1.1), dict(radar_v=-1.1),
  dict(lead_x=37.1), dict(stop_x=45.0, lead_x=50.1), dict(stop_x=45.0, lead_x=49.0, radar_d=50.1),
  dict(lead_x=float("nan")), dict(stop_x=float("nan")), dict(lead_v=float("nan")), dict(lead_prob=float("nan"))])
def test_a_moving_far_or_uncertain_car_is_not_known_to_stand_there(other):
  rule = StandingLeadStop()
  assert set(standing(rule, **other, n=20)) == {None}
  standing(rule, n=4)
  assert standing(rule, **other) == [None] and standing(rule, n=4) == [None] * 4  # one such frame starts over


def test_another_car_is_counted_from_the_start():
  """Codex review AC2: a car seen once was taken for the one confirmed before it, 3.9 m further away."""
  rule = StandingLeadStop()
  assert standing(rule, n=4) + standing(rule, track=(True, 11), n=4) + standing(rule, track=(False, -1), n=4) == [None] * 12
  assert standing(rule, n=5, radar_d=41.0)[-1] == 41.0
  assert set(standing(rule, n=20, track=(True, 11))) == {41.0}  # nor does it move a place once taken away from the car
  assert standing(rule, radar_d=39.0) == [39.0] and set(standing(rule, n=20)) == {39.0}


def test_a_car_without_a_number_is_the_same_one_only_where_it_should_be():
  """Codex review AD2, AE2: a lead only the camera sees has no number, so another one 3.9 m further away was the fifth frame of the first."""
  for track in ((False, -1), (True, 8)):
    rule = StandingLeadStop()
    assert standing(rule, n=4, track=track, radar_d=39.0) + standing(rule, track=track, n=4) == [None] * 8
    assert standing(rule, track=track) == [44.3]
    rule = StandingLeadStop()
    assert standing(rule, n=4, track=track, radar_d=42.4) + standing(rule, track=track, n=2) == [None] * 4 + [42.4] * 2  # the nearest of the five
  rule = StandingLeadStop()
  model = NS(position=NS(x=[0.0] * 31 + [37.2, 99.0]), leadsV3=[NS(prob=0.97, x=[46.0], v=[0.4])])
  for _ in range(5):  # 45 m/s: a car that stays 44.3 m ahead is driven after, or another one each frame
    lead = NS(status=True, vLead=0.6, dRel=44.3, radar=True, radarTrackId=8)
    rule.update(True, True, 45.0, model, NS(leadOne=lead, leadTwo=NS(status=False, dRel=0.0)), 999.0, 0.05)
  assert rule.place is None


@pytest.mark.parametrize("near", [
  dict(radar_d=35.0, track=(True, 11)), dict(second=35.0), dict(radar_d=35.0, v_ego=1.0), dict(radar_d=35.0, radar_v=5.0, lead_v=5.0),
  dict(detected=False, second=35.0, leads=0), dict(radar_d=35.0, lead_prob=0.1, red=False), dict(second=12.0, second_v=8.0), dict(second=12.0)])
def test_any_car_nearer_than_the_place_brings_it_nearer_for_good(near):
  """Codex review AD1: a nearer car first seen below 3 m/s held the car, and once it was gone the place was the old one. And of
  2026-12-30: one that passed 12 m ahead for a frame left a wall there, and the car braked with -3.6 m/s^2 for nothing."""
  rule = StandingLeadStop()
  assert standing(rule, n=5)[-1] == 44.3
  assert set(standing(rule, n=4, **near) + standing(rule, n=20)) == {35.2}  # up to 2 m before the model's end
  stands = near.get("radar_v", 0.6) < 1.0 and near.get("second_v", 0.0) < 1.0
  there = near.get("second", 35.0) if stands else 35.2
  assert standing(rule, n=5, **near) == [35.2] * 4 + [there] and set(standing(rule, n=20)) == {there}


def test_the_frames_of_one_nearer_car_do_not_count_for_another():
  """Codex review 2026-12-30: 14 frames of the car there, a little nearer than its place, and one of another at 12 m made that the place."""
  rule = StandingLeadStop()
  standing(rule, n=5)
  for n in range(14):
    standing(rule, radar_d=44.2 - 0.1 * n)
  assert standing(rule, radar_d=42.8, second=12.0) == [35.2] and set(standing(rule, n=20)) == {35.2}
  rule = StandingLeadStop()
  standing(rule, n=5)
  standing(rule, n=4, second=12.0)
  standing(rule, stopping=False)
  assert standing(rule, n=5)[-1] == 44.3 and standing(rule, second=12.0) == [35.2]  # nor those of the stop before


def test_a_path_without_an_end_does_not_let_a_passing_car_nearer():
  """Codex review 2026-12-30: with the end taken for 0 m the car that passed at 12 m was the place."""
  rule, nan = StandingLeadStop(), float("nan")
  standing(rule, n=5)
  assert standing(rule, second=12.0, second_v=8.0, stop_x=nan, end=nan) == [35.2] and set(standing(rule, n=17, end=nan)) == {35.2}
  standing(rule, stop_x=20.0)  # one end that is off does not count twice because the next is missing
  standing(rule, stop_x=nan, end=nan)
  assert standing(rule, second=12.0, second_v=8.0, end=nan) == [35.2]


def test_no_car_is_looked_for_in_a_stop_that_needs_firm_braking():
  """Codex review AD3, AE1: such a stop has too little road left to be moved."""
  far = [standing(StandingLeadStop(), n=5, v_ego=v, stop_x=32.0, lead_x=40.0, radar_d=38.5)[-1] for v in (7.9, 10.0, 11.2, 11.4)]
  assert far == [38.5, 38.5, 38.5, None]  # 1.0, 1.6, 1.96 and 2.03 m/s^2


def test_the_place_is_driven_down_and_not_taken_again_in_this_stop():
  rule = StandingLeadStop()
  standing(rule, n=5)
  for n in range(1, 120):
    assert drive(rule, 8.0) == pytest.approx(max(44.3 - 0.4 * n, 0.0), abs=0.01)
  assert set(standing(rule, n=20)) == {0.0}
  assert drive(rule, 10.0, stopping=False) is None
  assert standing(rule, n=5)[-1] == 44.3
  assert set(standing(rule, stopping=False)) == {None} == set(standing(rule, detected=False))  # another stop knows nothing of it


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
          v_end=0.0, track=8, n=1, bend=0.0):
  model_lead = NS(x=[lead_x] * 6, v=[lead_v] * 6, prob=prob, xStd=[2.0] * 6, yStd=[0.3] * 6, vStd=[0.3] * 6)
  one = NS(status=lead, dRel=(lead_x - 1.52 if radar_d is None else radar_d) if lead else 0.0, vRel=radar_v - v, vLead=radar_v if lead else 0.0,
           radar=lead and track >= 0, radarTrackId=track if lead else -1)
  sm = dict(
    carState=NS(vCluRatio=1.0, vEgo=v, aEgo=a, vEgoCluster=v, brakePressed=False, gasPressed=gas, leftBlinker=False,
                rightBlinker=False, steeringAngleDeg=steer, softHoldActive=0, standstill=v < 0.1),
    radarState=NS(leadOne=one, leadTwo=NS(status=False)), selfdriveState=NS(personality=0),
    modelV2=NS(position=NS(x=np.linspace(0.0, stop_x, 33), y=np.linspace(0.0, bend, 33)), velocity=NS(x=np.append(np.linspace(v, v_end, 32), v_end)),
               leadsV3=[model_lead], action=NS(desiredAcceleration=a)))
  states = []
  for _ in range(n):
    planner.update(sm, 50.0, "acc")
    states.append(planner.xState)
  return states


STATE = ("xState", "trafficState", "mode", "actual_stop_distance", "trafficStopModelLeadOffset", "stopping_count", "traffic_starting_count",
         "fakeCruiseDistance", "comfort_brake", "signal_green_active")


class Pair:
  """The planner beside one that knows of no standing car, on the same frames: the same states, and a stop short of that car."""

  def __init__(self, make):
    self.p, self.never = make(), make()
    self.never._standing_lead_stop = NS(update=lambda *a: None, place=None)
    self.moved, self.place, self.ends = 0, None, []

  def obstacle(self, p, v):
    return p.stop_dist + get_traffic_stop_distance_adjust(p.trafficStopDistanceAdjust, v, p.trafficStopModelLeadOffset)

  def frame(self, *, v=8.0, n=1, **kw):
    end, v_end = kw.get("stop_x", 36.8) * 31 / 32, kw.get("v_end", 0.0)  # the model's end is not its last point
    end += model_stop_rest(NS(position=NS(x=[end] * 32), velocity=NS(x=[v_end] * 32)), v)
    near = kw.get("radar_d", kw.get("lead_x", 44.0) - 1.52) if kw.get("lead", True) else np.inf
    for _ in range(n):
      self.ends = [at - 0.05 * v for at in (*self.ends[-8:], end)]
      state = frame(self.p, v=v, **kw)[0]
      frame(self.never, v=v, **kw)
      assert all(getattr(self.p, key) == getattr(self.never, key) for key in STATE)
      known = self.p._standing_lead_stop.place
      if known is None or state not in (XState.e2eStop, XState.e2eStopped) or self.p.trafficState == carrot_functions.TrafficState.off:
        assert known is not None or (self.p.stop_dist == self.never.stop_dist and self.p.signal_stop_accel_min == self.never.signal_stop_accel_min)
        self.place = None if known is None else known
        continue
      rule, keep, place = self.p._signal_stop_line, self.p.stop_distance, self.obstacle(self.p, v)
      self.moved += self.p.stop_dist > self.never.stop_dist
      # short of the car, also of any that was seen nearer: a place on the road that only comes nearer
      self.place = max(0.0, min(known if self.place is None else self.place - 0.05 * v, near))
      assert place <= near + 1e-6 and place <= self.place + 1e-6
      # and at most CAR_CLOSER past the model's end, but for one that asks for hard braking and has not stayed
      now, stays = min(self.p.xStop - 0.4 * v + 5.0, float(np.median(self.ends[-7:]))), float(np.median(rule._red_ends or [0.0]))
      if len(rule._red_ends) >= rule.ENDS_NEAR:
        closer = rule.CAR_CLOSER + keep
        assert place <= max(min(now, stays) + closer, min(v * v / (2 * rule.DECEL) + keep + rule.CAR_CLOSER + rule.MARGIN, stays + closer), 0.0) + 1e-6
      if v < rule.CREEP and rule._slowed:  # and is not told to speed up for it at the end of its braking
        assert place <= v * v / (2 * self.p.comfort_brake) + self.p.t_follow_last * v + keep + 1e-6
      if self.p.signal_stop_accel_min is not None and v >= 0.3:  # the limit leaves the braking that stops short of all that
        assert v * v / (2 * -self.p.signal_stop_accel_min) <= place - keep and place <= near + 1e-6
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
      assert now <= far - 1.52 + 0.01 and (last is None or last - now < 0.75 or v * v > 4.0 * end)  # nothing sudden, but for a firm stop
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
  assert pair.p._standing_lead_stop.place is None
  assert pair.frame(n=10) == XState.e2eStop
  assert pair.frame(v=8.0, stop_x=120.0, v_end=12.0, n=20) == XState.lead and pair.p._standing_lead_stop.place is None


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


class LinePair:
  """The planner with the stop at the model's end beside the one without it, on the same frames."""

  def __init__(self, make, adjust=-1.0):
    self.p, self.never = make(), make()
    self.never._signal_stop_line = None
    self.adjust, self.ends, self.moved = adjust, [], 0
    for one in (self.p, self.never):  # which reads its settings again every 100 frames
      one.trafficStopDistanceAdjust, number = adjust, one.params.get_float
      one.params = NS(**{**vars(one.params), "get_float": lambda key, *a, number=number: adjust * 100 if key == "TrafficStopDistanceAdjust" else number(key)})

  def obstacle(self, p, v):
    return max(0.0, p.stop_dist + get_traffic_stop_distance_adjust(p.trafficStopDistanceAdjust, v, p.trafficStopModelLeadOffset))

  def frame(self, *, v=12.0, n=1, lead=False, prob=0.1, **kw):
    end, v_end = kw.get("stop_x", 36.8) * 31 / 32, kw.get("v_end", 0.0)  # the model's end is not its last point
    end += model_stop_rest(NS(position=NS(x=[end] * 32), velocity=NS(x=[v_end] * 32)), v)
    for _ in range(n):
      self.ends = [at - 0.05 * v for at in (*self.ends[-8:], end)]
      state = frame(self.p, v=v, lead=lead, prob=prob, **kw)[0]
      frame(self.never, v=v, lead=lead, prob=prob, **kw)
      assert all(getattr(self.p, key) == getattr(self.never, key) for key in STATE)
      if state not in (XState.e2eStop, XState.e2eStopped):
        assert self.p.stop_dist == self.never.stop_dist and self.p.v_cruise == self.never.v_cruise
        continue
      rule, keep, offset = self.p._signal_stop_line, self.p.stop_distance, self.p.trafficStopModelLeadOffset
      adjust = max(get_traffic_stop_distance_adjust(self.adjust, speed, offset) for speed in (0.0, 1.0))
      place, before = self.p.stop_dist + adjust, self.never.stop_dist + adjust
      if self.p._standing_lead_stop.place is not None or self.p.trafficState == carrot_functions.TrafficState.off:  # its own tests; no obstacle
        continue
      # the car aims at the model's end, moved back by the setting, never past it, but for one that asks for hard braking and has not stayed
      comfortable = v * v / (2 * rule.DECEL) + keep
      now, stays = min(self.p.xStop - 0.4 * v, float(np.median(self.ends[-7:]))), float(np.median(rule._red_ends))
      back = min(self.adjust, -SignalStopLine.MARGIN) + keep
      if len(rule._red_ends) >= rule.ENDS_NEAR:
        assert place <= max(min(now, stays) + back, min(comfortable, stays + back), 0.0) + 1e-6
      if rule._car:  # as before, or with little braking where the car is faster than it was before
        assert place <= max(before, comfortable) + 1e-6
      if place > before + 1e-6:
        self.moved += 1
        if v < rule.CREEP and rule._slowed and not rule._car:  # and is not told to speed up for it at the end of its braking
          assert place <= v * v / (2 * self.p.comfort_brake) + self.p.t_follow_last * v + keep + 1e-6
    return state


def drive_up(pair, end, to, v=8.0, **kw):
  """Drive on until the model's end, a place on the road, is `to` metres ahead."""
  while end > to:
    end -= v * 0.05
    pair.frame(v=v, stop_x=end * 32 / 31, a=-0.7, **kw)
  return end


@pytest.mark.parametrize("adjust, short", [(-1.0, 1.5), (-1.5, 1.5), (-2.0, 2.0), (0.0, 1.5), (4.0, 1.5), (6.0, 1.5)])
def test_a_signal_stop_without_a_car_is_made_at_the_models_end(planner, adjust, short):
  """0000035b 18:50:52 (2026-12-26): the car stopped 13 m before the stop line, 6.5 m and more before the model's end."""
  pair = LinePair(planner, adjust)
  end = drive_up(pair, 85.0, 25.0)
  assert pair.p.xState == XState.e2eStop
  # what is left for the car: to the model's end, less the setting and the easing in of a far stop
  left, before = (pair.obstacle(p, 8.0) - p.stop_distance for p in (pair.p, pair.never))
  assert end - short - 2.5 < left <= end - short + 1e-6
  end = drive_up(pair, end, 8.0, v=5.0)
  left, before = (pair.obstacle(p, 5.0) - p.stop_distance for p in (pair.p, pair.never))
  assert end - short - 0.7 < left <= end - short + 1e-6
  assert adjust > 0 or before < left - 2.0


@pytest.mark.parametrize("seen", [dict(prob=0.6), dict(prob=0.1, lead=True, radar_v=0.0)])
def test_after_a_car_the_stop_is_made_as_before(planner, seen):
  """Codex 2026-12-27: whatever was made of a car that is lost again, some stop ended nearer to it, or harder, than before."""
  pair = LinePair(planner)
  end = drive_up(pair, 60.0, 34.0)
  assert pair.obstacle(pair.p, 8.0) > pair.obstacle(pair.never, 8.0) + 2.0
  pair.frame(v=8.0, stop_x=end * 32 / 31, lead_x=end + 2.0, lead_v=0.0, **seen)
  for v in (8.0, 6.0, 4.0, 2.0, 1.0):
    end = drive_up(pair, end, end - 0.05 * v * 10, v=v)
    rule = pair.p._signal_stop_line
    assert pair.p.xState == XState.e2eStop and rule._car
    assert pair.obstacle(pair.p, v) == pytest.approx(min(rule._aim, max(pair.obstacle(pair.never, v), v * v / 4.0 + pair.p.stop_distance)), abs=1e-6)


def test_a_car_that_the_driver_passes_does_not_hold_the_next_stop_back(planner):
  pair, alone = LinePair(planner), LinePair(planner)
  for one in (pair, alone):
    end = drive_up(one, 60.0, 34.0)
    one.frame(v=8.0, stop_x=end * 32 / 31, lead_x=end + 2.0, lead_v=0.0, prob=0.6 if one is pair else 0.1)
    one.frame(v=8.0, stop_x=140.0, v_end=8.0, gas=True)
    one.frame(v=8.0, n=260, stop_x=140.0, v_end=8.0)
    drive_up(one, 60.0, 34.0)
  assert pair.p.xState == XState.e2eStop and pair.obstacle(pair.p, 8.0) == alone.obstacle(alone.p, 8.0)


def test_a_car_driving_off_at_the_red_does_not_hold_the_stop_back(planner):
  pair, alone = LinePair(planner), LinePair(planner)
  for p in (pair, alone):
    drive_up(p, 60.0, 40.0)
  pair.frame(v=8.0, stop_x=41.0, lead_x=30.0, lead_v=9.0, prob=0.9)
  alone.frame(v=8.0, stop_x=41.0)
  assert pair.obstacle(pair.p, 8.0) == alone.obstacle(alone.p, 8.0)


def place_on_the_road(v):
  """step(end, n): n frames at v that end `end` metres after the start of the road; m on it to the obstacle, without the plan's own 1 m."""
  rule, lead, x = SignalStopLine(), NS(status=False), [0.0]
  def step(end, n=1, filtered=None):
    for _ in range(n):
      model = NS(position=NS(x=[max(end - x[0], 0.0)] * 33), velocity=NS(x=[0.0] * 33), leadsV3=[])
      far = (end if filtered is None else filtered) - x[0]
      rule.update(True, True, False, v, model, NS(leadOne=lead, leadTwo=lead), far + 0.4 * v, -1.0, 100.0, 6.5, 0.05)
      x[0] += 0.05 * v
    return x[0] + rule.stop_distance(0.0, -1.0, 0.0) - 1.0
  return rule, x, step


def eased(end, x, v):
  left = end - x[0]
  return x[0] + left * (1 - left / 50.0 * 0.3 * v * 3.6 / 100.0) - 1.5 + 6.5


@pytest.mark.parametrize("v, farther", [(8.0, SignalStopLine.FARTHER_RATE), (4.0, 0.0)])
def test_the_place_follows_a_farther_end_slowly(v, farther):
  _, x, step = place_on_the_road(v)
  held = step(42.0, 31)
  assert held == pytest.approx(eased(42.0, x, v), abs=0.2)
  assert step(72.0, 15) == pytest.approx(eased(42.0, x, v), abs=0.35)  # up to 15 may be wrong
  held = step(72.0)
  assert step(72.0, 20) == pytest.approx(held + 20 * 0.05 * farther, abs=0.3)


@pytest.mark.parametrize("v", [8.0, 4.0])
def test_the_place_follows_a_nearer_end_once_it_stays_and_lets_it_go_again(v):
  _, x, step = place_on_the_road(v)
  step(42.0, 31)
  assert step(28.0, 3, 42.0) == pytest.approx(eased(42.0, x, v), abs=0.2)  # three frames may be wrong
  comfortable = v * v / 4.0 + 6.5  # with two more it is followed as far as that brakes with 2 m/s^2 at most, and all the way once it stays
  assert step(28.0, 2, 42.0) == pytest.approx(max(eased(28.0, x, v), x[0] + comfortable), abs=0.3)
  assert step(28.0, 2, 42.0) <= 28.0 - 1.5 + 6.5 + 1e-6
  assert step(42.0, 12) == pytest.approx(eased(42.0, x, v), abs=0.35)  # 7 of these frames were wrong: Codex 2026-12-27
  assert step(28.0, 20) <= 28.0 - 1.5 + 6.5 + 1e-6
  assert step(42.0, 12) < 42.0  # it was there most of the time


@pytest.mark.parametrize("wrong", [4, 6])
@pytest.mark.parametrize("v", [5.6, 11.0])
def test_the_first_frames_of_a_red_do_not_say_where_it_ends(v, wrong):
  """Codex 2026-12-27: four ends 8 m nearer at the start of the red, and the car stopped 12 m short of the place."""
  _, x, step = place_on_the_road(v)
  step(18.0, wrong)
  assert step(40.0, 13) == pytest.approx(eased(40.0, x, v), abs=0.2)


def test_a_firm_stop_is_not_let_go_at_once_when_slow():
  """Codex 2026-12-27: the end came 1 m nearer for each metre, and at 3 m/s the obstacle went from 0 to 5.5 m within a frame."""
  rule, lead = SignalStopLine(), NS(status=False)
  v, x, places = 5.6, 0.0, []
  while v > 1.0:
    end = max(20.0 - x - min(max(x - 5.0, 0.0), 7.0), 0.3)
    rule.update(True, True, False, v, NS(position=NS(x=[end] * 33), velocity=NS(x=[0.0] * 33), leadsV3=[]), NS(leadOne=lead, leadTwo=lead), end + 0.4 * v, -1.0, 100.0, 6.5, 0.05)
    x, v = x + v * 0.05, v - (0.14 if end < 6.0 else 0.01)
    places.append((v, rule.stop_distance(0.0, -1.0, 0.0) - 1.0))
  steps = [after - before for (_, before), (v, after) in zip(places, places[1:], strict=False) if v < 3.5]
  assert min(place for v, place in places if v < 3.5) < 3.0 and max(steps) < 1.5


def test_a_slow_car_is_not_stopped_early(planner):
  """Codex 2026-12-27: a red at 10 km/h with 20 m left, and the car stopped 14.8 m before the end; 6.2 without all this."""
  pair, end = LinePair(planner), 30.0
  for _ in range(300):
    end -= 2.8 * 0.05
    if end < 3.0:
      break
    pair.frame(v=2.8, stop_x=(end if end < 20.0 else 140.0) * 32 / 31, v_end=0.0 if end < 20.0 else 8.0)
    if end < 16.0:
      left = pair.obstacle(pair.p, 2.8) - pair.p.stop_distance
      assert pair.p.xState == XState.e2eStop and end - 2.5 < left <= end - 1.5 + 1e-6 and left > pair.obstacle(pair.never, 2.8) - pair.p.stop_distance


def test_a_car_is_kept_in_mind_when_the_stop_was_interrupted_by_following_it(planner):
  """Codex 2026-12-27: e2eStop, lead, and e2eStop again without the car, and the plan aimed 4 m further on than before the change."""
  pair = LinePair(planner)
  end = drive_up(pair, 60.0, 44.0)
  for n in range(44):
    end -= 0.4
    pair.frame(v=8.0, a=-1.0, stop_x=end * 32 / 31, lead=n < 10, lead_x=end + 1.0, prob=0.9 if n < 10 else 0.1, lead_v=0.0, radar_v=0.0)
    assert n != 5 or pair.p.xState == XState.lead
  assert pair.p.xState == XState.e2eStop
  assert pair.p._signal_stop_line._aim - 1.0 > pair.obstacle(pair.p, 8.0) <= max(pair.obstacle(pair.never, 8.0), 16.0 + pair.p.stop_distance) + 1e-6


@pytest.mark.parametrize("gone, kept", [(10, True), (70, False)])
def test_a_car_standing_there_just_before_the_red_counts(planner, gone, kept):
  """With a lead the light is not looked at, so the red may only be seen once the lead is lost."""
  pair = LinePair(planner)
  end = drive_up(pair, 80.0, 74.0, v_end=8.0)
  for _ in range(100):
    end -= 0.05
    pair.frame(v=1.0, stop_x=140.0, v_end=8.0, lead=True, lead_x=end - 2.0, prob=0.9, lead_v=0.0, radar_v=0.0)
  assert pair.p.xState == XState.lead and pair.p.trafficState != carrot_functions.TrafficState.red
  pair.frame(v=1.0, n=gone, stop_x=140.0, v_end=8.0)
  for _ in range(20):
    end -= 0.05
    pair.frame(v=1.0, stop_x=20.0)
  assert pair.p.xState == XState.e2eStop and pair.p._signal_stop_line._car == kept


def test_a_light_taken_for_green_for_a_moment_leaves_the_stop_where_it_was(planner):
  """The filtered end is still on its way back then, and below 10 m the planner does not measure it again."""
  pair = LinePair(planner)
  end = drive_up(pair, drive_up(pair, 40.0, 20.0, v=5.0), 6.0, v=4.0)
  states = []
  for n in range(40):
    end = max(end - 0.1, 0.3)
    pair.frame(v=2.0 if n > 20 else 4.0, stop_x=(35.0 if n < 9 else end) * 32 / 31, v_end=8.0 if n < 9 else 0.0)
    states.append(pair.p.xState)
  assert XState.e2eCruise in states and pair.p.xState == XState.e2eStop
  assert pair.obstacle(pair.p, 2.0) <= end - 1.5 + pair.p.stop_distance + 0.2 < pair.obstacle(pair.never, 2.0)


@pytest.mark.parametrize("wrong", [3, 6, 9])
def test_a_light_not_seen_for_a_moment_does_not_move_the_stop_past_the_end(planner, wrong):
  """Codex 2026-12-27: with 6 frames the stop is not left, but the plan's own distance is wrong from then on."""
  pair = LinePair(planner)
  end = drive_up(pair, drive_up(pair, 40.0, 20.0, v=5.0), 6.0, v=4.0)
  for n in range(40):
    end = max(end - 0.1, 0.3)
    pair.frame(v=2.0 if n > 20 else 4.0, stop_x=(35.0 if n < wrong else end) * 32 / 31, v_end=8.0 if n < wrong else 0.0)
  assert pair.p.xState == XState.e2eStop
  assert pair.obstacle(pair.p, 2.0) <= end - 1.0 + pair.p.stop_distance + 0.2


def test_the_next_red_after_a_start_does_not_end_where_the_last_one_did(planner):
  """Codex 2026-12-27: 2.8 s after the start the median of the last red's ends, 7 m behind the car, was the place to stop: 22 m early."""
  pair = LinePair(planner)
  pair.frame(v=0.0, n=40, stop_x=0.5)
  v, gone = 0.0, 0.0
  for _ in range(56):
    v = min(v + 0.06, 3.1)
    gone += v * 0.05
    pair.frame(v=v, stop_x=90.0, v_end=10.0)
  for _ in range(20):
    gone += v * 0.05
    pair.frame(v=v, stop_x=(30.0 - gone) * 32 / 31)
  assert pair.p.xState == XState.e2eStop
  assert pair.obstacle(pair.p, v) >= pair.obstacle(pair.never, v)


@pytest.mark.parametrize("wrong", [1, 3])
def test_the_first_frames_of_a_red_may_be_wrong(planner, wrong):
  """Codex 2026-12-27: one end of 20 m instead of 39 m on the frame that began the stop, and the car stopped 11 m earlier."""
  pair, right = LinePair(planner), LinePair(planner)
  for one in (pair, right):
    end = drive_up(one, 75.0, 60.0, v_end=8.0)
    n = 0
    for _ in range(60):
      end -= 0.4
      one.frame(v=8.0, stop_x=(end - 18.0 if one is pair and 0 < n <= wrong else end) * 32 / 31)
      n += one.p.xState == XState.e2eStop
  assert pair.obstacle(pair.p, 8.0) >= right.obstacle(right.p, 8.0) - 1.0


@pytest.mark.parametrize("wrong", [3, 5])
def test_an_end_that_jumps_nearer_asks_for_no_hard_braking(planner, wrong):
  """Codex 2026-12-27: five frames that ended 5 m nearer made -2.8 m/s^2 of a stop that took -1.9."""
  pair = LinePair(planner)
  end = drive_up(pair, 60.0, 20.0, v=6.0)
  for _ in range(wrong):
    end -= 0.3
    pair.frame(v=6.0, stop_x=(end - 10.0) * 32 / 31)
    assert pair.obstacle(pair.p, 6.0) >= 6.0 ** 2 / 4.0 + pair.p.stop_distance - 0.8


def rolling(v, end, rest):
  """The model's path of a stop `rest` metres past its end, as v ~ distance^0.6 has it."""
  return NS(position=NS(x=[end] * 33), velocity=NS(x=[v * (rest / (end + rest)) ** 0.6] * 33), leadsV3=[])


@pytest.mark.parametrize("v, end, rest", [(4.6, 25.7, 4.1), (5.0, 29.4, 5.0), (6.0, 20.0, 0.0), (4.0, 18.0, 0.5)])
def test_a_path_that_ends_at_a_speed_stops_further_on(v, end, rest):
  """0000036f 20:31:23 (2026-12-30): at 16 km/h the 10 s path ended at 5 km/h and 16 m behind a standing car, and the car stopped 12.6 m
  behind it. What the model still had to roll was 4-5 m."""
  assert model_stop_rest(rolling(v, end, rest), v) == pytest.approx(rest, abs=0.01)
  rule, lead = SignalStopLine(), NS(status=False)
  for _ in range(31):
    rule.update(True, True, False, v, rolling(v, end, rest), NS(leadOne=lead, leadTwo=lead), end + v * 0.4, -1.0, 100.0, 5.0, 1e-6)
  assert rule.stop_distance(0.0, 0.0, 0.0) == pytest.approx(eased(end + rest, [0.0], v) - 1.5, abs=0.05)


def test_the_rest_is_bounded():
  assert model_stop_rest(rolling(5.0, 30.0, 20.0), 5.0) == 5.0
  assert model_stop_rest(rolling(9.0, 60.0, 20.0), 9.0) == pytest.approx(5.0 * (40 - 32.4) / 15)
  for model, v in ((rolling(12.0, 60.0, 9.0), 12.0), (rolling(5.0, 0.0, 9.0), 5.0), (rolling(0.4, 9.0, 9.0), 0.4), (rolling(5.0, 30.0, np.nan), 5.0),
                   (rolling(5.0, np.nan, 5.0), 5.0)):
    assert model_stop_rest(model, v) == 0.0


def line_with_a_car(v=6.0, end=25.0, frames=31, adjust=-1.0, **kw):
  rule, lead = SignalStopLine(), NS(status=False)
  for _ in range(frames):
    rule.update(True, True, False, v, rolling(v, end, 0.0), NS(leadOne=lead, leadTwo=lead), end + v * 0.4, adjust, kw.get("follow", 100.0), 5.0, 1e-6)
  return rule


def test_behind_a_standing_car_the_stop_is_a_little_past_the_models_end():
  """2026-12-30: the model ends 8-10 m behind a standing car, the stop lines in the pictures were 2-4 m past its end."""
  for adjust in (-1.0, -3.0, 0.5):
    rule = line_with_a_car(adjust=adjust)
    alone = rule.stop_distance(0.0, adjust, 0.0)
    past = {gap: rule.stop_distance(0.0, adjust, 0.0, 25.0 + gap - 1.52) - alone + min(adjust, -1.5) for gap in (8.0, 10.0, 12.0, 14.0, 30.0)}
    assert [past[gap] for gap in (8.0, 10.0, 14.0, 30.0)] == pytest.approx([2.0, 2.0, min(adjust, -1.5), min(adjust, -1.5)], abs=0.01)
    assert past[14.0] < past[12.0] < past[10.0]
  # and never nearer to it than the plan keeps to any car
  adjusted = max(get_traffic_stop_distance_adjust(-1.0, v, 0.0) for v in (0.0, 1.0))
  assert line_with_a_car().stop_distance(0.0, -1.0, 0.0, 26.0) + adjusted == 26.0


def test_the_stop_behind_a_car_does_not_let_the_brake_go_when_slow():
  rule = line_with_a_car()
  model = rolling(0.9, 4.0, 0.0)
  none = NS(leadOne=NS(status=False), leadTwo=NS(status=False))
  rule.update(True, True, False, 0.9, model, none, 4.0, -1.0, 6.2, 5.0, 1e-6)
  assert rule.stop_distance(0.0, 0.0, 0.0, 10.0) <= 6.2


NO_LEADS = (NS(status=False), NS(status=False))


def test_a_signal_stop_brakes_no_harder_than_it_needs():
  """0000036f 20:23-20:42 (2026-12-30): the plan braked with -0.47..-0.72 where the model asked for -0.17..-0.30, and crept the last metres."""
  rule = line_with_a_car()  # 25 m to the end, 22.7 to the place with the easing in
  place = rule.stop_distance(0.0, 0.0, 0.0) - 5.0
  assert rule.accel_min(6.0, 5.0, 0.0, NO_LEADS) == pytest.approx(-1.15 * 36.0 / 2 / (place - 1.2))
  assert rule.accel_min(3.0, 5.0, 0.0, NO_LEADS) == -0.4
  assert rule.accel_min(3.0, 5.0, -1.5, NO_LEADS) == pytest.approx(-1.3)  # the model wants to brake for something
  assert rule.accel_min(11.0, 5.0, 0.0, NO_LEADS) < -2.9 and rule.accel_min(12.0, 5.0, 0.0, NO_LEADS) is None  # a firm stop has no limit
  assert rule.accel_min(6.0, 5.0, float("nan"), NO_LEADS) is None


@pytest.mark.parametrize("d_rel, limited", [(40.0, True), (27.8, True), (27.5, False), (5.0, False), (float("nan"), False)])
@pytest.mark.parametrize("second", [False, True])
def test_a_car_nearer_than_the_stop_has_no_limit(d_rel, limited, second):
  leads = (NS(status=True, dRel=d_rel), NS(status=False))
  assert (line_with_a_car().accel_min(6.0, 5.0, 0.0, leads[::-1] if second else leads) is not None) == limited


def test_a_stop_with_room_for_a_car_out_of_sight_has_no_limit():
  rule, lead = line_with_a_car(), NS(status=False)
  model = rolling(6.0, 25.0, 0.0)
  model.leadsV3 = [NS(prob=0.6, x=[27.0], v=[0.0])]
  rule.update(True, True, False, 6.0, model, NS(leadOne=lead, leadTwo=lead), 27.4, -1.0, 100.0, 5.0, 1e-6)
  assert rule.accel_min(6.0, 5.0, 0.0, NO_LEADS) is None and rule.accel_min(6.0, 5.0, 0.0, NO_LEADS, 33.0) is not None


def test_there_is_a_limit_only_while_the_signal_stop_is_under_way(planner):
  p = planner()
  frame(p, lead=False, prob=0.1, stop_x=140.0, v_end=8.0, n=20)
  assert p.xState == XState.e2eCruise and p.signal_stop_accel_min is None
  frame(p, lead=False, prob=0.1, n=30)
  assert p.xState == XState.e2eStop and -1.5 < p.signal_stop_accel_min < -0.8  # 8 m/s and 36.8 m to the end
  p.user_stop_distance = 12.0
  frame(p, lead=False, prob=0.1)
  assert p.signal_stop_accel_min is None
  p = planner("CHEVROLET_BOLT_EUV")
  frame(p, lead=False, prob=0.1, n=30)
  assert p.xState == XState.e2eStop and p.signal_stop_accel_min is None


@pytest.mark.parametrize("v, stop_x, v_end, held", [
  (1.4, 3.2, 0.1, True), (2.5, 6.0, 0.9, True), (2.5, 6.0, 2.0, False),  # the path ends standing
  (1.4, 3.2, 2.0, True), (1.9, 15.4, 6.0, True), (2.1, 15.4, 6.0, False), (1.4, 24.0, 6.0, False), (1.4, 15.4, 12.0, False)])  # or creeps
def test_a_path_that_bends_away_does_not_end_a_stop_under_way(planner, v, stop_x, v_end, held):
  """0000036f 20:33:40 and 20:37:50 (2026-12-30): in the left turn lane the path to the red bent more than 5 m to the left with the last
  metres, so the red was lost at 4-5 km/h and the plan accelerated with 1.4 m/s^2 until the driver braked."""
  p = planner()
  frame(p, lead=False, prob=0.1, n=30)
  assert p.xState == XState.e2eStop
  states = frame(p, v=v, stop_x=stop_x, v_end=v_end, lead=False, prob=0.1, bend=-5.8, n=30)
  assert (states[-1] == XState.e2eStop and p.trafficState == carrot_functions.TrafficState.red) == held
  assert (p.stop_dist < 25.0) == held


@pytest.mark.parametrize("lead", [False, True])
def test_a_path_without_an_end_for_a_frame_changes_nothing(planner, lead):
  """Codex review 2026-12-30: the obstacle was 0 m ahead for 17 frames."""
  p, other = planner(), planner()
  for one in (p, other):
    frame(one, lead=False, prob=0.1, n=30)
    frame(one, lead=lead, prob=0.97 if lead else 0.1, n=10)
  frame(p, stop_x=float("nan"), lead=lead, prob=0.97 if lead else 0.1)
  frame(other, lead=lead, prob=0.97 if lead else 0.1)
  for _ in range(20):
    for one in (p, other):
      frame(one, lead=lead, prob=0.97 if lead else 0.1)
    assert p.xState == XState.e2eStop and p.stop_dist == pytest.approx(other.stop_dist, abs=0.5)


def test_a_path_that_bends_away_does_not_begin_a_stop(planner):
  p = planner()
  assert XState.e2eStop not in frame(p, lead=False, prob=0.1, bend=-5.8, n=40)
  assert XState.e2eStop in frame(p, lead=False, prob=0.1, bend=-4.8, n=40)


def test_electric_cars_keep_their_signal_stop_line(planner):
  assert planner("CHEVROLET_BOLT_EUV")._signal_stop_line is None
  assert planner("CHEVROLET_TRAVERSE")._signal_stop_line is not None


@pytest.mark.parametrize("seed", range(6))
def test_any_red_stays_short_of_the_end(planner, seed):
  """Ends that jump, leads that come, go and drive off, and any setting: LinePair checks every frame."""
  rng, moved = np.random.default_rng(100 + seed), 0
  for _ in range(40):
    pair = LinePair(planner, float(rng.choice([-6.0, -1.5, -1.0, 0.0, 4.0])))
    v, a = float(rng.uniform(2.0, 17.0)), 0.0
    end = float(v * v / rng.uniform(0.8, 3.0) + 5.0)
    far, lead_v, wrong, jump, lead, prob = end + float(rng.uniform(-4.0, 15.0)), 0.0, 0.0, 0, False, 0.1
    for n in range(260):
      if rng.random() < 0.02:
        lead, prob = bool(rng.random() < 0.4), float(rng.choice([0.1, 0.45, 0.6, 0.95]))
      if rng.random() < 0.02:
        jump, wrong = int(rng.integers(1, 20)), float(rng.choice([0.0, 5.0, 12.0, 30.0, 60.0, 160.0]))
      if rng.random() < 0.01:
        a = float(rng.uniform(-3.0, 1.0))
      if rng.random() < 0.02:
        lead_v = float(rng.choice([0.0, 0.0, 2.0, 3.0, 9.0]))
      pair.frame(v=v, a=a, stop_x=max(wrong if jump else end, 0.0) * 32 / 31, lead_x=max(far, 2.0), lead=lead, prob=prob, lead_v=lead_v, radar_v=lead_v,
                 gas=bool(rng.random() < 0.002))
      jump = max(jump - 1, 0)
      v = max(v + (a if n > 20 else 0.0) * 0.05, 0.0)
      end -= v * 0.05 * float(rng.uniform(0.9, 1.2))
      far += (lead_v - v) * 0.05
    moved += pair.moved
  assert moved > 500
