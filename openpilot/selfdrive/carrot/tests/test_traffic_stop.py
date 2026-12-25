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


# --- StandingLeadStop: a car standing just past the stop point takes a signal stop over (GM engine cars)


def standing(rule, *, approaching=True, detected=True, v_ego=8.0, stop_x=37.2, lead_prob=0.95,
             lead_x=46.0, lead_v=0.4, radar_v=0.6, radar_d=44.3, leads=1, n=1):
  model = NS(position=NS(x=[0.0] * 31 + [stop_x, 99.0]), leadsV3=[NS(prob=lead_prob, x=[lead_x], v=[lead_v])] * leads)
  return [rule.update(approaching, detected, v_ego, model, NS(vLead=radar_v, dRel=radar_d)) for _ in range(n)]


def test_a_standing_car_takes_the_stop_over_after_five_frames():
  assert standing(StandingLeadStop(), n=6) == [False] * 4 + [True] * 2  # 0000034e 14:23:55, 8.8 m past the model's end


@pytest.mark.parametrize("other", [
  dict(approaching=False), dict(detected=False), dict(v_ego=0.2), dict(radar_d=44.8), dict(radar_d=float("nan")), dict(leads=0),
  dict(lead_prob=0.89), dict(lead_v=1.1), dict(lead_v=-1.1), dict(radar_v=1.1), dict(radar_v=-1.1),
  dict(lead_x=46.3), dict(lead_x=37.1), dict(stop_x=45.0, lead_x=50.1),
  dict(lead_x=float("nan")), dict(stop_x=float("nan")), dict(lead_v=float("nan")), dict(lead_prob=float("nan"))])
def test_a_moving_far_or_uncertain_car_keeps_the_signal_stop(other):
  rule = StandingLeadStop()
  assert not any(standing(rule, **other, n=20))
  standing(rule, n=4)
  assert standing(rule, **other) == [False] and standing(rule, n=4) == [False] * 4  # one such frame starts over


@pytest.mark.parametrize("car, op_long, supported", [
  ("CHEVROLET_TRAVERSE", True, True), ("CHEVROLET_TRAILBLAZER", True, True), ("CHEVROLET_TRAVERSE", False, False),
  ("CADILLAC_CT6_ACC", True, True), ("CHEVROLET_BOLT_EUV", True, False), ("CHEVROLET_VOLT_2019", True, False), ("CHEVROLET_BOLT_CC", True, False),
  ("KIA_EV6", True, False)])
def test_only_gm_engine_cars_hand_the_stop_over(car, op_long, supported):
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
          v_end=0.0, n=1):
  model_lead = NS(x=[lead_x] * 6, v=[lead_v] * 6, prob=prob, xStd=[2.0] * 6, yStd=[0.3] * 6, vStd=[0.3] * 6)
  one = NS(status=lead, dRel=(lead_x - 1.52 if radar_d is None else radar_d) if lead else 0.0, vRel=radar_v - v, vLead=radar_v if lead else 0.0)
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


def test_the_planner_hands_a_signal_stop_to_the_car_standing_there(planner):
  """0000034e 14:23:52-14:24:04 (2026-12-25): the lead was lost at the red and came back; the car stopped 14.1 m behind."""
  p = planner()
  assert frame(p, lead=False, prob=0.2, n=30)[-1] == XState.e2eStop
  assert frame(p, n=6) == [XState.e2eStop] * 4 + [XState.lead] * 2


def test_the_red_comes_back_when_that_car_drives_off(planner):
  """Codex review 2026-12-25 R3: the lead ran the red, and nothing kept the car from following it."""
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert frame(p, n=6)[-1] == XState.lead
  assert set(frame(p, stop_x=30.0, lead_x=37.0, radar_v=2.0, n=4)) == {XState.lead}  # a queue closing up
  assert p.trafficState == carrot_functions.TrafficState.red
  assert frame(p, stop_x=22.0, lead_x=33.0, lead_v=4.0, radar_v=4.0, n=8)[-1] == XState.e2eStop and p.stop_dist < 30.0


@pytest.mark.parametrize('steer', [49.0, 50.0, 90.0])
def test_the_red_comes_back_on_a_turned_wheel(planner, steer):
  """Codex review S2: a new signal stop does not begin at 50 degrees or more, but one under way goes on."""
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert frame(p, n=6)[-1] == XState.lead
  frame(p, stop_x=30.0, lead_x=37.0, steer=steer, n=4)
  assert p.trafficState == carrot_functions.TrafficState.red
  assert frame(p, stop_x=22.0, lead_x=33.0, lead_v=4.0, radar_v=4.0, steer=steer, n=8)[-1] == XState.e2eStop and p.stop_dist < 30.0


def test_the_stop_that_comes_back_is_not_further_away(planner):
  """Codex review T2: the model's end wandered 3.8 m out while the lead drove off, and the stop stayed 3.6 m further away."""
  p, never = planner(), planner()
  never._standing_lead_stop = None
  end, v = 8.0, 2.0
  for q in (p, never):
    frame(q, v=v, stop_x=end, lead=False, prob=0.2, n=30)
  far, back = [], None
  for n in range(135):
    v -= 0.0125
    end -= v * 0.05
    lead_v = min(max(n - 5, 0) * 0.1, 4.0)
    kw = dict(v=v, stop_x=end + min(3.8, max(0.0, (n - 5) * 0.22), max(0.0, (52 - n) * 0.22)), lead_x=end + 8.6, lead_v=lead_v, radar_v=lead_v)
    state = frame(p, **kw)[0]
    frame(never, **kw)
    if n > 4 and state == XState.e2eStop:
      back = n if back is None else back
      far.append(p.stop_dist - never.stop_dist)
  assert 30 < back < 40 and max(far) < 0.5


def test_a_lead_that_drives_off_already_is_not_taken_again(planner):
  """Codex review T5: the filtered end of two lost frames let the 2 m rule take it every six frames."""
  p = planner()
  frame(p, v=6.0, stop_x=31.0, lead=False, prob=0.2, n=30)
  end, v, states, lead_x = 31.0, 6.0, [], 37.0
  for n in range(62):
    v -= 0.55 * 0.05
    end -= v * 0.05
    gone, lead_v = n in (34, 35), min(max(n - 9, 0) * 0.1, 4.0)
    lead_x += (lead_v - v) * 0.05
    states += frame(p, v=v, stop_x=160.0 if gone else end, lead_x=lead_x, lead=not gone, prob=0.1 if gone else 0.97, lead_v=lead_v, radar_v=lead_v)
  assert XState.lead in states[:34] and set(states[36:]) == {XState.e2eStop}


def test_a_stop_as_good_as_made_does_not_follow_the_lead_that_left(planner):
  """Codex review U2: under 0.3 m/s the 2 m rule took the lead that drives off again, without the watch, and the red was
  gone from the plan."""
  p = planner()
  frame(p, v=2.0, stop_x=9.2, lead=False, prob=0.2, n=30)
  end, v, states, lead_x, lead_v = 9.2, 2.0, [], 14.0, 0.0
  for n in range(218):
    v = max(v - 0.0125, 0.21 if n <= 197 else 0.0)
    end -= v * 0.05
    lead_v = min(max(n - 148, 0) * 0.1, 4.0)
    lead_x += (lead_v - v) * 0.05
    states += frame(p, v=v, stop_x=end + min(4.0, max(0.0, (n - 139) * 0.22), max(0.0, (192 - n) * 0.22)), lead_x=lead_x,
                    lead_v=lead_v, radar_v=lead_v)
  back = next(n for n in range(149, 218) if states[n] != XState.lead)
  assert back < 185 and XState.e2eStopped in states[back:] and XState.lead not in states[back:]
  assert p.stop_dist < 2.0 and p.v_cruise == 0.0
  frame(p, v=0.0, stop_x=160.0, v_end=10.0, lead_x=lead_x, lead_v=4.0, radar_v=4.0, n=10)  # the green lets it follow
  assert p.trafficState == carrot_functions.TrafficState.green and p.xState == XState.lead and p.v_cruise > 10.0


@pytest.mark.parametrize("ends, seen, green", [
  (179, {189}, range(179, 183)),  # the lead shows up once more, in the last frame of a short green
  (181, range(184), range(181, 187))])  # it is followed while the signal is not seen, and lost before the green
def test_a_stop_as_good_as_made_comes_back_only_at_a_red(planner, ends, seen, green):
  """Codex review V2: the lead lost at a green, or with no signal seen, put the car back into a stop that nothing ended."""
  p = planner()
  frame(p, v=2.0, stop_x=9.2, lead=False, prob=0.2, n=30)
  end, v, states, lead_x, lead_v, signals = 9.2, 2.0, [], 14.0, 0.0, []
  for n in range(260):
    v = max(v - 0.0125, 0.21 if n <= 197 else 0.0)
    end -= v * 0.05
    lead_v = min(max(n - 148, 0) * 0.1, 4.0)
    lead_x += (lead_v - v) * 0.05
    on = n < 179 or n in seen
    states += frame(p, v=v, stop_x=end if n < ends else 160.0, v_end=10.0 if n in green else 0.0, lead_x=lead_x, lead_v=lead_v,
                    radar_v=lead_v, lead=on, prob=0.97 if on else 0.1)
    signals.append(p.trafficState)
  assert states[178] == XState.e2eStopped and carrot_functions.TrafficState.green in signals
  assert carrot_functions.TrafficState.red not in signals[ends:]
  assert states[192:] == [XState.e2eCruise] * 68 and p.v_cruise > 10.0


def test_the_watch_outlasts_a_frame_without_lead_and_signal(planner):
  """At a walking pace both lost for a frame are no reason to stop, nor to forget the stop: the next red without the lead is it."""
  p = planner()
  frame(p, v=2.0, stop_x=9.2, lead=False, prob=0.2, n=30)
  assert frame(p, v=1.0, stop_x=5.0, lead_x=11.0, n=8)[-1] == XState.lead
  frame(p, v=0.25, stop_x=1.0, lead_x=8.0, lead_v=0.0, radar_v=0.0, n=20)
  assert frame(p, v=0.25, stop_x=160.0, lead=False, prob=0.1) == [XState.e2eCruise]
  assert set(frame(p, v=0.25, stop_x=1.0, lead_x=8.0, lead_v=0.0, radar_v=0.0, n=20)) == {XState.lead}
  frame(p, v=0.25, stop_x=160.0, lead=False, prob=0.1)
  assert frame(p, v=0.25, stop_x=1.0, lead=False, prob=0.1, n=12)[-1] == XState.e2eStopped and p.v_cruise == 0.0


def lost_near_the_end(planner, *, v0, rate, top, gone, stop_x, v_end, steer=0.0, n=301):
  """A handed over stop at 2 m/s down to v0; from frame 156 on the lead is lost for good and the signal for `gone` frames."""
  p = planner()
  frame(p, v=2.0, stop_x=9.2, lead=False, prob=0.2, n=30)
  end, v, out = 9.2, 2.0, []
  for k in range(n):
    v = max(v - 0.0125, v0) if k < 156 else min(max(v + rate * 0.05, 0.0), top)
    end = max(end - v * 0.05, 0.0)
    on, unseen = k < 156, 156 <= k < 156 + gone
    state = frame(p, v=v, stop_x=stop_x if unseen else end, v_end=v_end if unseen else 0.0, lead_x=end + 6.0, lead_v=0.0, radar_v=0.0, lead=on,
                  prob=0.97 if on else 0.1, steer=min(max(k - 125, 0) * 2.0, steer))[0]
    out.append((state, p.trafficState, p.stop_dist, p.v_cruise))
  return out


@pytest.mark.parametrize("top", [0.299, 0.30, 0.36, 1.0])
@pytest.mark.parametrize("gone", [1, 2, 4, 8])
@pytest.mark.parametrize("stop_x", [30.0, 160.0])
def test_a_stop_as_good_as_made_comes_back_where_it_was(planner, top, gone, stop_x):
  """Codex review W1: the filtered model end of the frames without the red was taken as the stop point, 42 m instead of 1.2."""
  out = lost_near_the_end(planner, v0=0.25, rate=0.4, top=top, gone=gone, stop_x=stop_x, v_end=0.0)
  assert out[155][0] == XState.lead
  back = next(k for k in range(156, 301) if out[k][1] == carrot_functions.TrafficState.red and out[k][0] != XState.lead)
  assert back < 175 and out[-1][3] == 0.0
  for state, _, distance, v_cruise in out[back:]:  # e2eStopped shows the filtered end, as it always did, and does not go there
    assert (state == XState.e2eStop and distance < 1.3 and v_cruise < 1.0) or (state == XState.e2eStopped and v_cruise == 0.0)


@pytest.mark.parametrize("steer", [0.0, 49.0, 50.0, 55.0, 90.0])
@pytest.mark.parametrize("gone", [1, 4, 5, 6, 10, 40])
def test_a_car_that_comes_to_stand_still_waits_for_the_red(planner, steer, gone):
  """Codex review W2: the watch ended under 0.1 m/s, and with the wheel turned the red did not count as a new stop."""
  out = lost_near_the_end(planner, v0=0.21, rate=-0.5, top=2.0, gone=gone, stop_x=22.0, v_end=1.8, steer=steer)
  assert out[155][0] == XState.lead
  back = next(k for k in range(156, 301) if out[k][1] == carrot_functions.TrafficState.red)
  assert back < 156 + gone + 12 and {state for state, *_ in out[back + 1:]} == {XState.e2eStopped} and out[-1][3] == 0.0


def two_planners(planner):
  pair = planner(), planner()
  for p in pair:
    for k in range(30):
      frame(p, v=2.0, stop_x=12.2 - 0.1 * k, lead=False, prob=0.2)
  return pair


def same_as_without_the_handover(p, plain, frames, back, nearer=1e-6, further=1e-6):
  """frames: the arguments of frame() one after the other. From frame `back` on the stop is the one of a planner that never
  hands it over. In frame `back` itself that one may begin anew, with the end as it is, before the ratio for the speed is
  applied; and any stop takes its comfort brake from its second frame on.
  nearer, further: m it may differ by."""
  handed = False
  for k, kw in enumerate(frames):
    state, other = frame(p, **kw)[0], frame(plain, **kw)[0]
    handed |= state == XState.lead and other == XState.e2eStop
    if k >= back:
      assert state == other and (state != XState.e2eStop or -further < plain.stop_dist - p.stop_dist < max(nearer, 0.7 if k == back else 0.0)), k
      assert k == back or -1.5 * further < plain.v_cruise - p.v_cruise < 1.5 * nearer, k
  assert handed and p.xState in (XState.e2eStop, XState.e2eStopped)


@pytest.mark.parametrize("e", [round(11.5 + 0.05 * k, 2) for k in range(24)])
def test_a_stop_that_comes_back_while_the_end_moves_is_no_nearer(planner, e):
  """Codex review Z1: it took the end only once 17 frames were all beyond 10 m, and else stayed 4.5 m short of it."""
  p, plain = planner(), planner()
  plain._standing_lead_stop = None
  frames = []
  for i in range(-30, 116):
    t = 0.05 * i
    d, seen = 6 * t - 0.5 * max(t, 0)**2, 0 <= i < 14
    frames.append(dict(v=6 - max(t, 0), a=-1.0 if i >= 0 else 0.0, stop_x=max(e - d + min(6.0, max(0.0, (i - 3) * 0.4)), 0.0), lead_x=e + 8.5 - d,
                       lead=seen, prob=0.97 if seen else 0.1, lead_v=0.0, radar_v=0.0))
  same_as_without_the_handover(p, plain, frames, back=30 + 14, nearer=0.35, further=0.35)  # one frame without the red


@pytest.mark.parametrize("again", [(), (24,), (23, 24), (20,)])
@pytest.mark.parametrize("wrong", [range(17, 25), range(17, 21), range(22, 30)])
def test_a_stop_that_comes_back_twice_is_no_further(planner, again, wrong):
  """Codex review Z2: ends of 30 m were kept for 16 frames after the lead was seen once more, and let go of within one."""
  p, plain = planner(), planner()
  plain._standing_lead_stop = None
  frames = [dict(v=8.0, stop_x=32.0 - 0.4 * k, lead=False, prob=0.2) for k in range(30)]
  for k in range(80):
    t = 0.05 * k
    v, d, seen = 8.0 - 1.6 * t, 8.0 * t - 0.8 * t * t, k < 14 or k in again
    frames.append(dict(v=v, a=-1.6, stop_x=30.0 if k in wrong else max(20.0 - d, 0.0), lead_x=28.0 - d, lead=seen, prob=0.97 if seen else 0.1,
                       lead_v=0.0, radar_v=0.0))
  same_as_without_the_handover(p, plain, frames, back=30 + max(again, default=14) + 1, nearer=3.0 if again else 1e-6)


@pytest.mark.parametrize("unseen, back, gap, wrong, seen_end", [
  (range(30, 55), 94, 8.2, None, 0.0), (range(30, 55), 94, 8.2, None, 2.0), (range(60, 63), 94, 6.0, 30.0, 0.0), (range(60, 65), 94, 6.0, 30.0, 0.0),
  (range(60, 65), 94, 6.0, 30.0, 1.6), (range(80, 85), 110, 6.0, 30.2, 1.6), (range(80, 85), 110, 6.0, 30.25, 1.6), (range(80, 85), 110, 6.0, 60.0, 1.6)])
@pytest.mark.parametrize("leaves", [None, 3.0])
def test_a_stop_after_a_lead_at_the_end_is_no_further_than_a_new_one(planner, unseen, back, gap, wrong, seen_end, leaves):
  """Codex review 13 AA1, AA2: the end came near the lead while it was unseen, and the 2 m rule took it. When it was lost once
  more, or drove off, the stop was the one of before, or the ends from before a gap in the red put it 10 m away."""
  p, plain = planner(), planner()
  plain._standing_lead_stop = None
  handed, compared, away = False, 0, 0.0
  for k in range(-30, 116):
    t = 0.05 * k
    v, x = 6.0 - max(t, 0.0), 18.0 - 6.0 * t + 0.5 * max(t, 0.0)**2
    seen = 0 <= k < back and k not in unseen
    end = x + (0.25 * max(0, min(k - 29, 69 - k)) if wrong is None else 0.0) + (seen_end if unseen[-1] < k < back else 0.0)
    lead_v = 0.0 if leaves is None or k < back - 12 else min((k - back + 12) * 0.4, leaves)
    away += lead_v * 0.05
    kw = dict(v=v, a=-1.0 if k >= 0 else 0.0, stop_x=wrong if wrong and k in unseen else end, lead_x=x + gap + away, lead=seen,
              prob=0.97 if seen else 0.1, lead_v=lead_v, radar_v=lead_v)
    state, other = frame(p, **kw)[0], frame(plain, **kw)[0]
    handed |= state == XState.lead and other == XState.e2eStop
    if k >= back:
      assert state in (XState.e2eStop, XState.e2eStopped)
      if other == state and p.trafficState == plain.trafficState == carrot_functions.TrafficState.red:
        compared += 1
        assert p.stop_dist < plain.stop_dist + 1e-6 and p.v_cruise < plain.v_cruise + 0.3, k
  assert handed and compared > 4 and (p.stop_dist < 4.0 or wrong == 60.0)  # that far off they reach over the gap in any filter


@pytest.mark.parametrize("wrong_frames", [4, 5, 8])
def test_a_lead_lost_again_while_rolling_leaves_no_stop_far_ahead(planner, wrong_frames):
  """Codex review 13 AA1: five ends of 30 m at 0.3 m/s moved the stop point from 2 m to 11 m, and it stayed there."""
  p, plain = two_planners(planner)
  plain._standing_lead_stop = None
  end, v, lead_x, lead_v = 9.2, 2.0, 15.2, 0.0
  for k in range(206):
    v = max(v - 0.0125, 0.25) if k < 170 else min(v + 0.02, 0.6)
    lead_v = min(max(k - 159, 0) * 0.05, 0.6)
    end = max(end - v * 0.05, 0.0)
    lead_x += (lead_v - v) * 0.05
    wrong, seen = 130 <= k < 130 + wrong_frames, k < 190 and not 130 <= k < 130 + wrong_frames
    kw = dict(v=v, stop_x=30.0 if wrong else end, lead_x=lead_x, lead_v=lead_v, radar_v=lead_v, lead=seen, prob=0.97 if seen else 0.1)
    frame(p, **kw)
    frame(plain, **kw)
    if k >= 190:
      assert p.xState in (XState.e2eStop, XState.e2eStopped) and p.stop_dist < plain.stop_dist + 0.5 and p.stop_dist < 1.6, k


@pytest.mark.parametrize("unseen", [range(130, 135), range(133, 135), range(132, 137), range(125, 130), range(128, 144), range(2)])
@pytest.mark.parametrize("wrong", [60.0, 160.0])
@pytest.mark.parametrize("lost", [60, 138, 145, 160])
def test_a_red_missed_just_before_the_stop_was_made_leaves_the_stop_point(planner, unseen, wrong, lost):
  """Codex review X1: the filtered end of those frames was taken as the stop point, 52 m, and kept from there on. Missed
  just before the handover, it was handed over as 0 m."""
  p, plain = two_planners(planner)
  plain._standing_lead_stop = None
  end, v, states = 9.2, 2.0, []
  for k in range(301):
    v = max(v - 0.0125, 0.25) if k < 140 else min(v + 0.02, 0.36)
    end = max(end - v * 0.05, 0.0)
    kw = dict(v=v, lead_x=end + 6.0, lead_v=0.0, radar_v=0.0, lead=k < lost, prob=0.97 if k < lost else 0.1)
    states += frame(p, stop_x=wrong if k in unseen else end, **kw)
    frame(plain, stop_x=wrong if k in unseen else end, **kw)
    if k > max(lost, unseen[-1] + 1):
      assert states[-1] in (XState.e2eStop, XState.e2eStopped)
      as_without = wrong == 60.0 and abs(p.stop_dist - plain.stop_dist) < 1e-6  # the red stays seen with an end of 60 m
      assert states[-1] == XState.e2eStopped or end - 0.6 < p.stop_dist < end + 1.0 or as_without
  assert states[4] == XState.lead and states[-1] != XState.lead and p.v_cruise == 0.0


@pytest.mark.parametrize("slow", [0.25, 0.35])
@pytest.mark.parametrize("lost, again", [(175, ()), (190, ()), (205, ()), (235, ()), (190, range(210, 220)), (190, range(224, 230)), (190, (224,)),
                                         (190, range(224, 243))])
def test_the_red_after_the_place_of_that_car_is_another_one(planner, lost, again, slow):
  """Codex review X2: the lead was lost with no signal seen, before its old place was passed, and the next red was 0 m away.
  Y1: so it was when that lead, driving off, showed up again meanwhile."""
  p, never = two_planners(planner)
  never._standing_lead_stop = None
  end, v, lead_x, lead_v, after = 9.2, 2.0, 15.2, 0.0, []
  for k in range(301):
    v = max(v - 0.0125, slow) if k < 156 else min(v + 0.04, 3.0)
    lead_v = min(max(k - 139, 0) * 0.08, 2.0)
    lead_x += (lead_v - v) * 0.05
    end = 34.0 if k == 240 else end - v * 0.05
    moving = 156 <= k < 240
    seen = k < lost or k in again
    frames = dict(v=v, stop_x=20.0 + 5.0 * v if moving else max(end, 0.0), v_end=min(4.7, v + 1.85) if moving else 0.0, lead_x=lead_x,
                  lead_v=lead_v, radar_v=lead_v, lead=seen, prob=0.97 if seen else 0.1)
    frame(p, **frames)
    frame(never, **frames)
    if k > 243:
      after.append(abs(p.stop_dist - never.stop_dist))
  assert p.trafficState == carrot_functions.TrafficState.red and p.xState == XState.e2eStop
  assert max(after) < 0.1 and p.stop_dist > 20.0


@pytest.mark.parametrize("wrong", [{}, {20: 60.0}, {20: 60.0, 24: 60.0, 28: 60.0}, {16: 1.0, 25: 5.0}, {14: 60.0}, {13: 60.0, 17: 0.0}])
def test_one_wrong_end_at_the_red_does_not_move_the_stop(planner, wrong):
  """Codex review Y2: the mean of the ends at the red took it in, and the stop was 2.6 m further away for 15 frames."""
  p, never = planner(), planner()
  never._standing_lead_stop = None
  for q in (p, never):
    frame(q, v=8.0, stop_x=20.0, lead=False, prob=0.2, n=30)
  end, v, lead_x, states = 20.0, 8.0, 28.0, []
  for k in range(45):
    kw = dict(v=v, stop_x=wrong.get(k, end), lead_x=lead_x, lead_v=0.0, radar_v=0.0, lead=k < 14, prob=0.97 if k < 14 else 0.1)
    states += frame(p, **kw)
    frame(never, **kw)
    if k >= 14:
      assert states[-1] == XState.e2eStop and p.trafficState == carrot_functions.TrafficState.red
      assert abs(p.stop_dist - never.stop_dist) < 0.7
      assert k == 14 or abs(p.v_cruise - never.v_cruise) < 0.25  # the comfortable brake counts from the second frame of any stop
    v -= 0.08
    end -= v * 0.05
    lead_x -= v * 0.05
  assert XState.lead in states[:14]


def test_the_next_signal_stop_keeps_its_own_distance(planner):
  """The kept stop point ends with the watch: a red first seen where the lead stood is measured as any other."""
  p, fresh = planner(), planner()
  frame(p, v=2.0, stop_x=9.2, lead=False, prob=0.2, n=30)
  assert frame(p, v=1.0, stop_x=5.0, lead_x=11.0, n=8)[-1] == XState.lead
  frame(p, v=0.25, stop_x=1.0, lead_x=8.0, lead_v=0.0, radar_v=0.0, n=20)
  for q in (p, fresh):
    frame(q, v=4.0, stop_x=160.0, lead_x=30.0, lead_v=6.0, radar_v=6.0, n=60)  # 12 m on, no green seen
  for k in range(40):
    kw = dict(v=4.0, stop_x=40.0 - 0.2 * k, lead=False, prob=0.1)
    assert frame(p, **kw) == frame(fresh, **kw) and p.stop_dist == pytest.approx(fresh.stop_dist, abs=0.01)
  assert p.xState == XState.e2eStop and p.stop_dist > 10.0


def test_the_two_metre_rule_keeps_the_watch(planner):
  """Codex review S3: both lost for two frames put the filtered model end behind the lead; that lead then ran the red."""
  p = planner()
  frame(p, v=6.0, stop_x=31.0, lead=False, prob=0.2, n=30)
  end, states = 31.0, []
  for n in range(75):
    end -= 0.3
    gone, lead_v = n in (6, 7), min(max(n - 26, 0) * 0.1, 4.0)
    states += frame(p, v=6.0, stop_x=160.0 if gone else end, lead_x=end + 6.0, lead=not gone, prob=0.1 if gone else 0.97, lead_v=lead_v, radar_v=lead_v)
  assert states[5] == XState.lead and states[6] == XState.e2eStop and XState.lead in states[8:30]
  assert states[-1] == XState.e2eStop and p.stop_dist < 15.0


def test_the_red_comes_back_when_another_car_further_away_is_the_lead(planner):
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert frame(p, n=6)[-1] == XState.lead
  assert frame(p, stop_x=34.0, lead_x=58.0, n=8)[-1] == XState.e2eStop


def test_the_stop_comes_back_with_the_lead_lost_and_no_red(planner, monkeypatch):
  """Codex reviews N3, Q3: both were missed in the same frame; from e2eCruise the red is not seen while the car brakes."""
  p, never = planner(), planner()
  never._standing_lead_stop = None
  frame(p, lead=False, prob=0.2, n=30)
  frame(never, lead=False, prob=0.2, n=30)
  assert frame(p, n=6)[-1] == XState.lead and frame(never, n=6)[-1] == XState.e2eStop
  gone = dict(lead=False, prob=0.1, a=-1.4)
  assert frame(p, stop_x=160.0, **gone) == frame(never, stop_x=160.0, **gone) == [XState.e2eStop]
  assert frame(p, stop_x=33.0, n=20, **gone) == frame(never, stop_x=33.0, n=20, **gone) == [XState.e2eStop] * 20
  assert p.stop_dist == pytest.approx(never.stop_dist, abs=0.1) and p.stop_dist < 40.0
  assert set(frame(p, stop_x=33.0, lead_x=40.0, n=20)) == {XState.e2eStop}  # and is not handed over again


def test_the_handover_ends_where_the_lead_stood(planner):
  """A green nobody saw: the lead of a red long passed brings no stop back at the next one."""
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert frame(p, n=6)[-1] == XState.lead
  assert set(frame(p, stop_x=160.0, lead_v=12.0, radar_v=12.0, v=12.0, n=100)) == {XState.lead}  # 60 m on
  assert set(frame(p, lead_v=12.0, radar_v=12.0, v=12.0, n=30)) == {XState.lead}


def test_a_signal_stop_is_handed_over_once(planner):
  """Codex review N4: two standing cars, 6 and 12 m past the stop point, taking turns as the lead every five frames."""
  p = planner()
  frame(p, v=6.0, stop_x=20.0, lead=False, prob=0.2, n=30)
  states = []
  for n in range(40):
    stop = 20.0 - 0.3 * n
    states += frame(p, v=6.0, stop_x=stop, lead_x=stop + (6.0 if n % 10 < 5 else 12.0))
  assert states[4] == XState.lead and set(states[9:]) <= {XState.lead, XState.e2eStop}
  assert sum(a != b for a, b in zip(states[4:], states[5:], strict=False)) <= 1


def test_a_lost_lead_ends_the_handover_for_that_stop(planner):
  """Codex review P9: the red still there and one frame in six without the lead, and the stop was handed over six times."""
  p = planner()
  frame(p, v=6.0, stop_x=20.0, lead=False, prob=0.2, n=30)
  states = []
  for n in range(40):
    stop = 20.0 - 0.3 * n
    seen = n % 6 != 5
    states += frame(p, v=6.0, stop_x=stop, lead_x=stop + 6.0, lead=seen, prob=0.97 if seen else 0.1)
  assert states[4] == XState.lead and set(states[5:]) == {XState.e2eStop}


def test_the_drivers_gas_ends_the_handover(planner):
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  frame(p, n=6)
  frame(p, gas=True)
  assert set(frame(p, stop_x=33.0, lead_x=44.0, lead_v=4.0, radar_v=4.0, n=30)) == {XState.lead}


def test_a_stop_made_behind_that_car_is_an_ordinary_one(planner):
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert frame(p, n=6)[-1] == XState.lead
  frame(p, v=0.0, stop_x=1.0, lead_x=7.0, n=10)
  assert set(frame(p, v=0.0, stop_x=1.0, lead_x=9.0, lead_v=3.0, radar_v=3.0, n=20)) == {XState.lead}


def test_the_car_the_plan_follows_must_stand_there_too(planner):
  """Codex review R4: the model's lead 8 m past the stop point, the radar's 13.5 m."""
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert set(frame(p, radar_d=50.0, n=40)) == {XState.e2eStop}


def test_the_planner_keeps_the_signal_stop_for_a_car_far_past_it(planner):
  p = planner()
  frame(p, stop_x=30.0, lead=False, prob=0.2, n=30)
  assert set(frame(p, stop_x=30.0, lead_x=45.0, n=40)) == {XState.e2eStop}


def test_a_stop_already_made_is_not_handed_over(planner):
  p = planner()
  frame(p, lead=False, prob=0.2, n=30)
  assert frame(p, n=4)[-1] == XState.e2eStop and frame(p, v=0.0)[-1] == XState.e2eStopped  # stopped on the fifth frame
  p = planner()
  frame(p, stop_x=30.0, lead=False, prob=0.2, n=30)
  assert frame(p, v=0.0, stop_x=1.0, lead=False, prob=0.2, n=40)[-1] == XState.e2eStopped
  assert set(frame(p, v=0.0, stop_x=1.0, lead_x=8.0, n=40)) == {XState.e2eStopped}


def test_electric_cars_keep_their_signal_stop(planner):
  p = planner("CHEVROLET_BOLT_EUV")
  assert p._standing_lead_stop is None
  frame(p, lead=False, prob=0.2, n=30)
  assert set(frame(p, n=40)) == {XState.e2eStop}
