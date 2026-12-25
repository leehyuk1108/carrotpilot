"""The camera has to confirm a radar track while the car tells its radar that it is parked (vision_gate.py)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController
from openpilot.selfdrive.carrot.radar_motion.vision_gate import CLOSING_FAST, HOLD_S, SPEED_OFF, SPEED_ON, TRACK_GAP_S, VisionGate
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
  # 000000ea--e0b627d5e4 segment 4, 19:07:57: a "car" 14 -> 12 m ahead, sliding from 2 m to 0.9 m right, 1 m/s faster
  return [Point(7, 14.0 - 0.7 * t, min(-2.0 + 1.5 * t, -0.9), v_rel=1.0, trackState=2)]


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


def gate_step(gate, t, *, d=20.0, y=0.0, v_rel=0.0, prob=0.0, vision_d=20.0, vision_y=0.0, v_ego=25.0, track=7):
  point = SimpleNamespace(source="frontRadar", track_id=track, d_rel=d, y_rel=y, v_rel=v_rel)
  return gate.update(t, v_ego, [point], model_with_lead(vision_d, vision_y, v_ego, probability=prob))


def test_one_look_from_the_camera_lasts_two_seconds():
  gate = VisionGate()
  assert gate_step(gate, 0.0) == {KEY}
  assert not gate_step(gate, 0.05, prob=0.9)
  for i in range(2, 41):  # to 1.95 s after the look
    assert not gate_step(gate, i * DT), i
  assert HOLD_S == 2.0
  assert gate_step(gate, 0.05 + HOLD_S + 0.05) == {KEY}


@pytest.mark.parametrize("change, kept", [
  ({"vision_y": 1.8}, True), ({"vision_y": 2.4}, False), ({"vision_d": 26.5}, True), ({"vision_d": 28.0}, False),
  ({"prob": 0.45}, False), ({"v_rel": CLOSING_FAST, "prob": 0.0}, True), ({"v_rel": CLOSING_FAST + 0.2, "prob": 0.0}, False),
])
def test_what_counts_as_the_same_car(change, kept):
  assert (not gate_step(VisionGate(), 0.0, **({"prob": 0.9} | change))) is kept


@pytest.mark.parametrize("change", [{"d": 27.0}, {"y": 2.5}, {"t": 0.05 + TRACK_GAP_S + 0.05}])
def test_a_reused_track_id_is_a_new_object(change):
  gate = VisionGate()
  assert not gate_step(gate, 0.0, prob=0.9)
  assert not gate_step(gate, 0.05)
  assert gate_step(gate, change.pop("t", 0.1), **change) == {KEY}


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
