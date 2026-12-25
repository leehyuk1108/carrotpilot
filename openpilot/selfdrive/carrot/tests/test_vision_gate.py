"""The camera has to confirm a radar track while the car tells its radar that it is parked (vision_gate.py)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController
from openpilot.selfdrive.carrot.radar_motion.vision_gate import (
  CLOSED_D, CLOSING, CLOSING_OFF, CLOSING_S, SPEED_OFF, SPEED_ON, STEP_S, TRACK_GAP_S, VisionGate,
)
from openpilot.selfdrive.carrot.tests.test_radar_motion_predictor import Point, model_with_lead

DT = 0.05
KEY = ("frontRadar", 7)


def drive(point_at, model_at, *, fault=True, v_ego=25.0, seconds=3.0):
  """The real controller over 20 Hz frames; point_at(t) -> the radar points, model_at(t) -> the model."""
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  return [controller.update(i * DT, v_ego, point_at(i * DT), model_at(i * DT), radar_standstill_fault=fault)
          for i in range(int(seconds / DT))]


def radar_leads(outputs):
  return [out for out in outputs if any(lead and lead["radar"] for lead in (out.lead_one, out.lead_two))]


def empty_road(_):
  return model_with_lead(115.0, 1.0, 28.0, probability=0.01)


def barrier(t):
  # like 000000ea--e0b627d5e4 segment 4, 19:07:57: a "car" 13 -> 15 m ahead, sliding from 2 m to 0.9 m right, 1-2 m/s faster
  return [Point(7, 13.0 + 1.0 * t, min(-2.0 + 1.5 * t, -0.9), v_rel=1.0, trackState=2)]


def test_a_barrier_the_camera_never_sees_is_not_a_lead():
  before = drive(barrier, empty_road, fault=False)
  assert radar_leads(before)  # what braked the car
  after = drive(barrier, empty_road)
  assert not radar_leads(after)
  assert not any(out.leads_cutin or out.lead_cutin_risk or out.leads_center for out in after)


def test_the_side_lists_keep_it():
  # They answer whether a lane is free, so a track is never taken out of them.
  def beside(_):
    return [Point(7, 14.0, -3.0, v_rel=0.5, trackState=2)]
  before, after = drive(beside, empty_road, fault=False), drive(beside, empty_road)
  assert any(out.leads_right for out in before)
  assert [(o.leads_left, o.leads_right, o.lead_left, o.lead_right, o.leads_left2, o.leads_right2) for o in before] == \
         [(o.leads_left, o.leads_right, o.lead_left, o.lead_right, o.leads_left2, o.leads_right2) for o in after]


def test_a_lead_the_camera_sees_is_followed_as_before():
  def car(t):
    return [Point(7, 30.0 - 2.0 * t, 0.2, v_rel=-2.0, trackState=2)]

  def seen(t):
    return model_with_lead(32.0 - 2.0 * t, 0.2, 23.0, probability=0.95)
  before, after = drive(car, seen, fault=False), drive(car, seen)
  assert before[-1].lead_one["radar"] and before[-1].lead_one["radarTrackId"] == 7
  assert before == after


def test_a_car_closing_fast_needs_no_camera():
  # 000000cd segment 55, 16:53:48: 55 km/h, a real car 22 m ahead closing at 6 m/s; the camera found it 0.4 s later
  def car(t):
    return [Point(7, 40.0 - 6.0 * t, 0.7, v_rel=-6.0, trackState=2)]
  before = drive(car, empty_road, fault=False, v_ego=15.3)
  assert radar_leads(before)
  assert before == drive(car, empty_road, v_ego=15.3)


def test_the_camera_lead_is_used_when_the_radar_one_is_not():
  # A barrier 12 m ahead must not replace the real car the camera follows at 60 m.
  def seen(_):
    return model_with_lead(60.0, 0.0, 25.0, probability=0.98)
  after = drive(barrier, seen)
  assert after[-1].lead_one and not after[-1].lead_one["radar"] and after[-1].lead_one["dRel"] == pytest.approx(60.0, abs=3.0)


@pytest.mark.parametrize("looks_s", [0.0, 0.5, 0.95, 3.0])
def test_a_followed_car_stays_when_the_camera_loses_it_and_it_brakes(looks_s):
  # Codex reviews 12-25: 50 km/h, 12 m behind a real car the camera drops after a while (0 = one frame); it brakes at
  # 2 m/s^2 from 5 s on
  def gap(t):
    return 12.0 - max(0.0, t - 5.0) ** 2

  def car(t):
    return [Point(7, gap(t), 0.0, v_rel=-2.0 * max(0.0, t - 5.0), trackState=2)]

  def seen(t):
    return model_with_lead(12.0, 0.0, 13.9, probability=0.98) if t <= looks_s else empty_road(t)
  before, after = (drive(car, seen, fault=f, v_ego=13.9, seconds=7.0) for f in (False, True))
  assert all(out.lead_one and out.lead_one["radar"] for out in after[20:])
  assert before == after


@pytest.mark.parametrize("v_rel", [-3.0, -2.5, -2.375, -1.5])
def test_a_car_cutting_in_while_closing_is_taken_without_the_camera(v_rel):
  # Codex reviews 12-25: 58 km/h, 18 m ahead, closing, from the next lane into ours
  def car(t):
    return [Point(7, 18.0 + v_rel * t, min(-3.0 + 1.5 * t, 0.0), v_rel=v_rel, trackState=2)]
  before = drive(car, empty_road, fault=False, v_ego=16.0, seconds=2.5)
  assert any(out.lead_cutin_risk for out in before) and any(out.leads_cutin for out in before) and radar_leads(before)
  assert before == drive(car, empty_road, v_ego=16.0, seconds=2.5)


def test_a_closing_speed_that_flickers_at_the_threshold_is_closing():
  def car(t):
    return [Point(7, 18.0 - 1.4375 * t, 0.0, v_rel=CLOSING + (0.125 if round(t / DT) % 2 else 0.0), trackState=2)]
  before = drive(car, empty_road, fault=False, v_ego=16.0)
  assert radar_leads(before)
  assert before == drive(car, empty_road, v_ego=16.0)


def test_a_car_we_braked_for_is_not_dropped_when_the_braking_worked():
  # Codex review 12-25: it closed at 3 m/s, our braking matched its speed; dropping it then sped us up at it again
  def car(t):
    return [Point(7, 18.0 - 3.0 * min(t, 2.0) + 0.5 * max(0.0, t - 2.0), 0.0, v_rel=-3.0 if t < 2.0 else 0.5, trackState=2)]
  before, after = (drive(car, empty_road, fault=f, v_ego=16.0, seconds=12.0) for f in (False, True))
  assert after[-1].lead_one and after[-1].lead_one["radarTrackId"] == 7
  assert before == after


def test_a_slowly_closing_car_is_taken_once_it_has_come_nearer():
  def car(t):
    return [Point(7, 18.0 - 0.75 * t, 0.0, v_rel=-0.75, trackState=2)]
  after = drive(car, empty_road, v_ego=16.0, seconds=8.0)
  first = next(i * DT for i, out in enumerate(after) if out.lead_one)
  assert first == pytest.approx(CLOSED_D / 0.75, abs=0.5)
  assert all(out.lead_one for out in after[int(first / DT) + 1:])


def test_a_barrier_beside_the_real_lead_is_not_that_lead():
  # Codex review 12-25: the camera and track 8 agree on a car at 18 m; track 7 at 14 m slides in from 2.7 m right
  def both(t):
    return [Point(8, 18.0, 0.0, v_rel=0.0, trackState=2), Point(7, 14.0 - 0.5 * t, min(-2.7 + 1.0 * t, -0.8), v_rel=-0.5, trackState=2)]

  def seen(_):
    return model_with_lead(18.0, 0.0, 16.0, probability=0.95)
  assert any(out.lead_two and out.lead_two["radarTrackId"] == 7 for out in drive(both, seen, fault=False, v_ego=16.0))
  after = drive(both, seen, v_ego=16.0)
  assert after[-1].lead_one["radarTrackId"] == 8
  assert not any(lead and lead["radarTrackId"] == 7 for out in after for lead in (out.lead_one, out.lead_two, out.lead_cutin_risk))
  assert not any(out.leads_cutin for out in after)


def test_the_speed_is_followed_through_frames_without_a_model_path():
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  no_path = SimpleNamespace(position=SimpleNamespace(x=(), y=()), leadsV3=())
  controller.update(0.0, SPEED_ON, barrier(0.0), no_path, radar_standstill_fault=True)
  assert controller.vision_gate.active
  controller.update(DT, SPEED_OFF - 0.1, barrier(DT), no_path, radar_standstill_fault=True)
  assert not controller.vision_gate.active


def gate_step(gate, t, *, d=20.0, y=0.0, v_rel=0.0, prob=0.0, vision_d=20.0, vision_y=0.0, v_ego=25.0, track=7):
  point = SimpleNamespace(source="frontRadar", track_id=track, d_rel=d, y_rel=y, v_rel=v_rel)
  gate.update_speed(v_ego)
  return gate.update(t, [point], model_with_lead(vision_d, vision_y, v_ego, probability=prob))


def test_one_look_from_the_camera_is_enough_until_the_radar_loses_it():
  gate = VisionGate()
  assert gate_step(gate, 0.0) == {KEY}
  assert not gate_step(gate, 0.05, prob=0.9)
  for i in range(2, 401):
    assert not gate_step(gate, i * DT), i
  assert gate_step(gate, 400 * DT + TRACK_GAP_S + 0.05) == {KEY}


def closing_for(gate, seconds, t=0.0, d=20.0):
  """Closing at CLOSING from t on; the time and range of the last frame."""
  for i in range(round(seconds / DT) + 1):
    now, at = t + i * DT, d + CLOSING * i * DT
    assert not gate_step(gate, now, d=at, v_rel=CLOSING), i
  return now, at


def test_closing_counts_while_it_lasts_and_is_a_real_car_after_a_while():
  gate = VisionGate()
  assert not gate_step(gate, 0.0, v_rel=CLOSING)
  assert not gate_step(gate, 0.05, v_rel=CLOSING_OFF)
  assert gate_step(gate, 0.10, v_rel=CLOSING_OFF + 0.1) == {KEY}  # one fast frame says nothing about the next
  t, d = closing_for(gate, CLOSING_S - DT, 0.15)
  assert gate_step(gate, t + DT, d=d) == {KEY}
  t, d = closing_for(gate, CLOSING_S, t + 2 * DT, d)
  for i in range(1, 200):
    assert not gate_step(gate, t + i * DT, d=d), i


def test_a_hole_in_the_radar_is_not_time_spent_closing():
  # Codex review 12-25: gone from 0.10 s, back with one fast frame
  gate = VisionGate()
  assert gate_step(gate, 0.10) == {KEY}
  t, d = closing_for(gate, 0.15, 0.15)
  assert STEP_S < 0.18 <= TRACK_GAP_S
  assert not gate_step(gate, t + 0.18, d=d + CLOSING * 0.18, v_rel=CLOSING)
  assert gate_step(gate, t + 0.23, d=d + CLOSING * 0.18) == {KEY}


def test_coming_three_meters_nearer_is_a_real_car():
  gate = VisionGate()
  n = int(CLOSED_D / 0.05)
  for i in range(n):
    assert gate_step(gate, i * DT, d=20.0 - 0.05 * i, v_rel=-0.99) == {KEY}, i
  for i in range(n + 1, n + 100):
    assert not gate_step(gate, i * DT, d=20.0 - CLOSED_D - 0.01), i


@pytest.mark.parametrize("change, kept", [
  ({"vision_y": 1.8}, True), ({"vision_y": 2.4}, False), ({"vision_d": 26.5}, True), ({"vision_d": 28.0}, False),
  ({"prob": 0.45}, False), ({"v_rel": CLOSING, "prob": 0.0}, True), ({"v_rel": CLOSING + 0.2, "prob": 0.0}, False),
])
def test_what_counts_as_the_same_car(change, kept):
  assert (not gate_step(VisionGate(), 0.0, **({"prob": 0.9} | change))) is kept


@pytest.mark.parametrize("change", [
  {"d": 27.0}, {"y": 2.5}, {"t": 0.05 + TRACK_GAP_S + 0.05},
  {"d": 14.5, "y": 0.25, "t": 0.2},  # Codex review 12-25: 5.5 m nearer in 0.15 s at the same speed as us
  {"d": 18.75, "y": 0.75, "v_rel": 0.875, "t": 0.35},  # and another car near the same place after 0.3 s
])
def test_a_reused_track_id_is_a_new_object(change):
  gate = VisionGate()
  assert not gate_step(gate, 0.0, prob=0.9)
  assert not gate_step(gate, 0.05)
  change = dict(change)
  assert gate_step(gate, change.pop("t", 0.1), **change) == {KEY}


def test_a_fast_car_is_the_same_object_after_a_gap():
  gate = VisionGate()
  assert not gate_step(gate, 0.0, d=40.0, v_rel=10.0, prob=0.9, vision_d=40.0)
  assert not gate_step(gate, 0.15, d=41.5, v_rel=10.0)


def test_it_works_above_45_kph_and_remembers_what_it_saw_below():
  gate = VisionGate()
  assert not gate_step(gate, 0.0, v_ego=SPEED_ON - 0.1)
  assert gate_step(gate, 0.05, v_ego=SPEED_ON) == {KEY}
  assert gate_step(gate, 0.10, v_ego=SPEED_OFF + 0.1) == {KEY}
  assert not gate_step(gate, 0.15, v_ego=SPEED_OFF - 0.1)
  assert not gate_step(gate, 0.20, v_ego=SPEED_ON - 0.1, prob=0.9)
  assert not gate_step(gate, 0.25, v_ego=SPEED_ON)


def test_the_memory_does_not_outlive_the_fault():
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  controller.update(0.0, 25.0, barrier(0.0), empty_road(0.0), radar_standstill_fault=True)
  assert controller.vision_gate.tracks and controller.vision_gate.active
  controller.update(DT, 25.0, barrier(DT), empty_road(DT))
  assert not controller.vision_gate.tracks and not controller.vision_gate.active
