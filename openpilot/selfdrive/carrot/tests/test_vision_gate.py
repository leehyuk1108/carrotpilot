"""The camera has to confirm a radar track while the car tells its radar a wrong speed (vision_gate.py)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController
from openpilot.selfdrive.carrot.radar_motion.vision_gate import (
  CENTER_S, CENTER_Y, CLOSED_D, CLOSING, CLOSING_OFF, CLOSING_S, HEALTHY_S, RECEDING, SPEED_OFF, SPEED_ON, STEP_S,
  TRACK_GAP_S, TURN_S, VisionGate,
)
from openpilot.selfdrive.carrot.tests.test_radar_motion_predictor import Point, model_with_lead

DT = 0.05
KEY = ("frontRadar", 7)


def drive(point_at, model_at, *, fault=True, v_ego=25.0, seconds=3.0, fault_from=0.0):
  """The real controller over 20 Hz frames; point_at(t) -> the radar points, model_at(t) -> the model."""
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  return [controller.update(i * DT, v_ego, point_at(i * DT), model_at(i * DT), radar_speed_fault=fault and i * DT >= fault_from - 1e-6)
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


WALLS = [
  # 000000fd--5836e54c59 (2026-12-26), the fault begun at 82 km/h: a wall on the right, the two hardest slowdowns (-2.6 and
  # -2.2 m/s^2). It goes away from us, turns and is gone after 0.15 s of closing at 1.5 m/s or more. (dRel, yRel, vRel)
  [(10.75, -2.92, 8.5), (11.38, -2.92, 8.25), (11.88, -2.87, 8.12), (12.25, -2.57, 6.62), (12.5, -2.3, 5.88),
   (13, -2.17, 5.38), (13.25, -2.04, 4.88), (13.62, -1.96, 4.25), (13.88, -1.84, 3.75), (14.12, -1.72, 3.25),
   (14.25, -1.61, 2.62), (14.5, -1.52, 2.12), (14.62, -1.4, 1.5), (14.75, -1.48, 1.12), (15, -1.83, 1),
   (15.12, -1.78, 0.5), (15.12, -1.71, 0), (15.12, -1.65, -0.5), (15, -1.57, -1), (14.88, -1.49, -1.5),
   (14.75, -1.45, -2.12)],
  [(9.62, -2.67, 4.25), (10, -2.69, 3.88), (10.25, -2.67, 3.5), (10.25, -2.61, 3.12), (10.38, -2.31, 2.25),
   (10.5, -2.25, 1.75), (10.62, -2.19, 1.38), (10.62, -2.12, 0.88), (10.75, -2.1, 0.38), (10.75, -2.03, 0),
   (10.75, -1.98, -0.5), (10.62, -1.91, -1), (10.62, -1.87, -1.38), (10.5, -1.8, -1.88), (10.38, -1.76, -2.38)],
]


@pytest.mark.parametrize("track", WALLS)
def test_a_wall_that_closes_only_just_before_it_vanishes_is_not_a_lead(track):
  def wall(t):
    i = round(t / DT) - 20
    return [Point(7, *track[i][:2], v_rel=track[i][2], trackState=2)] if 0 <= i < len(track) else []
  before, after = (drive(wall, empty_road, fault=f, v_ego=22.0) for f in (False, True))
  assert radar_leads(before)
  assert not radar_leads(after) and not any(out.leads_cutin or out.lead_cutin_risk or out.leads_center for out in after)


@pytest.mark.parametrize("prob, distance", [(0.45, 15.0), (0.95, 24.0)])
def test_the_camera_does_not_vouch_for_such_a_wall_with_another_car(prob, distance):
  # Codex review 12-26: leadOne takes a track at once if the camera sees a car within 15 m of it, or is not sure of one.
  def wall(t):
    i = round(t / DT) - 20
    return [Point(7, *WALLS[1][i][:2], v_rel=WALLS[1][i][2], trackState=2)] if 0 <= i < len(WALLS[1]) else []

  def far_car(_):
    return model_with_lead(distance, 0.0, 24.0, probability=prob)
  before, after = (drive(wall, far_car, fault=f, v_ego=22.0) for f in (False, True))
  assert radar_leads(before)
  assert not radar_leads(after)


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


@pytest.mark.parametrize("seen_until", [2.95, -1.0])
def test_a_car_followed_when_the_fault_begins_on_the_road_stays(seen_until):
  # Codex review 12-26: 90 km/h, a real car 12 m ahead; the camera has just lost it when the fault is found, or never saw it
  # and the radar alone did, long before the fault. It brakes a second later.
  def gap(t):
    return 12.0 - 2.25 * max(0.0, t - 4.0) ** 2

  def car(t):
    return [Point(7, gap(t), 0.7, v_rel=-4.5 * max(0.0, t - 4.0), trackState=2)]

  def seen(t):
    return model_with_lead(12.0, 0.7, 25.0, probability=0.95) if t <= seen_until else empty_road(t)
  before, after = (drive(car, seen, fault=f, seconds=5.5, fault_from=3.0) for f in (False, True))
  assert after[-1].lead_one and after[-1].lead_one["radarTrackId"] == 7
  assert before == after


def braking(d0, v_rel, start, brake, dur, v_ego=25.0):
  """A real car at y -1 m that brakes, as the radar has it while we keep our speed."""
  def car(t):
    s = min(max(0.0, t - start), dur)
    return [Point(7, d0 + v_rel * t - brake * s * s / 2 - brake * s * max(0.0, t - start - dur), -1.0,
                  v_rel=v_rel - brake * s, trackState=2)]
  return car


def test_a_car_that_brakes_while_the_fault_is_found_stays():
  # Codex review 12-26: the radar has it for 1.5 s, it went from +1.75 m/s to closing within 0.5 s and we brake for it.
  car = braking(16.0, 1.75, 1.0, 7.0, 0.8)
  before, after = (drive(lambda t: car(t - 0.5) if t >= 0.5 else [], empty_road, fault=f, seconds=2.4, fault_from=2.0)
                   for f in (False, True))
  assert before[41].lead_one
  assert [o.lead_one for o in before] == [o.lead_one for o in after]


def test_a_car_that_turned_at_once_is_lead_one_without_another_wait():
  # Codex review 12-26: 6 m/s^2, closing from 1.54 s; leadOne waits 0.25 s by itself.
  leads = drive(braking(16.0, 1.75, 1.0, 6.0, 1.0), empty_road, seconds=2.2)
  first = next(i for i, o in enumerate(leads) if o.lead_one)
  assert first * DT <= 1.85 + 1e-6
  assert not any(o.lead_two or o.leads_cutin or o.lead_cutin_risk for o in leads[:first])


def test_a_barrier_that_came_after_the_fault_began_is_not_known():
  # The fault is found 2 s after it began, so the radar already saw barriers as cars then.
  def later(t):
    return barrier(t - 3.0) if t >= 3.0 else []
  before, after = (drive(later, empty_road, fault=f, seconds=6.0, fault_from=3.5) for f in (False, True))
  assert radar_leads(before[70:])
  assert not radar_leads(after[70:])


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


def test_a_car_in_the_middle_of_our_lane_is_taken_after_two_seconds():
  # The camera never sees it and it does not close: the barriers were there for 1.8 s at most.
  def car(_):
    return [Point(7, 18.0, 0.3, v_rel=0.0, trackState=2)]
  after = drive(car, empty_road, v_ego=16.0, seconds=6.0)
  first = next(i * DT for i, out in enumerate(after) if out.lead_one)
  assert first == pytest.approx(CENTER_S, abs=0.4)
  assert all(out.lead_one for out in after[int(first / DT) + 1:])


def test_with_a_car_in_sight_the_leads_are_chosen_as_before():
  # Codex review 12-25: 90 km/h, a real car 12 m ahead. The camera sees it, but 3 m too far for 1.65 s, nearer to a
  # reflection at 15 m. The real one must not be hidden for that.
  def both(t):
    return [Point(7, 12.0 - 1.0 * t, 0.0, v_rel=-1.0, trackState=2), Point(8, 15.0 + 0.5 * t, -1.125, v_rel=0.5, trackState=2)]

  def seen(t):
    off = (3.0, -0.375) if t < 1.65 else (0.0, 0.0)
    return model_with_lead(12.0 - 1.0 * t + off[0], off[1], 24.0, probability=0.95)
  before, after = drive(both, seen, fault=False), drive(both, seen)
  assert after[0].lead_one["radarTrackId"] == after[-1].lead_one["radarTrackId"] == 7
  assert before == after


def test_frames_without_a_model_path_do_not_forget_a_car():
  # Codex review 12-25: the radar never lost it, the model had no path for four frames
  no_path = SimpleNamespace(position=SimpleNamespace(x=(), y=()), leadsV3=())

  def car(_):
    return [Point(7, 12.0, 0.0, v_rel=0.0, trackState=2)]

  def seen(t):
    if t < 1.1:
      return model_with_lead(12.0, 0.0, 25.0, probability=0.95)
    return no_path if 1.225 < t < 2.2 else empty_road(t)
  before, after = drive(car, seen, fault=False, seconds=5.0), drive(car, seen, seconds=5.0)
  assert after[-1].lead_one and not after[30].lead_one
  assert before == after


def test_the_speed_is_followed_through_frames_without_a_model_path():
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  no_path = SimpleNamespace(position=SimpleNamespace(x=(), y=()), leadsV3=())
  controller.update(0.0, SPEED_ON, barrier(0.0), no_path, radar_speed_fault=True)
  assert controller.vision_gate.active
  controller.update(DT, SPEED_OFF - 0.1, barrier(DT), no_path, radar_speed_fault=True)
  assert not controller.vision_gate.active


PATH = ((0.0, 0.0), (100.0, 0.0))


def gate_step(gate, t, **kwargs):
  """The tracks that are not followed, or only as leadOne."""
  unseen, turned = gate_both(gate, t, **kwargs)
  assert not unseen & turned
  return unseen | turned


def gate_both(gate, t, *, fault=True, d=20.0, y=0.0, v_rel=0.0, prob=0.0, vision_d=20.0, vision_y=0.0, v_ego=25.0, track=7, path=(), measured=None):
  point = SimpleNamespace(source="frontRadar", track_id=track, d_rel=d, y_rel=y, v_rel=v_rel)
  gate.update_state(t, v_ego, fault)
  return gate.update(t, t if measured is None else measured, [point], model_with_lead(vision_d, vision_y, v_ego, probability=prob), path)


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


@pytest.mark.parametrize("before, gap_s, waits", [
  (RECEDING, TURN_S, True), (RECEDING, TURN_S + DT, False), (RECEDING - 0.1, DT, False), (8.0, 0.4, True),
])
def test_a_track_that_turned_at_once_has_to_close_for_a_while(before, gap_s, waits):
  # The walls of 000000fd went from +8 m/s to -2 m/s within a second and were gone. A car would have to brake at 5 m/s^2.
  gate, n = VisionGate(), round(CLOSING_S / DT)
  assert gate_step(gate, 0.0, v_rel=before) == {KEY}
  for i in range(1, round(gap_s / DT)):
    assert gate_step(gate, i * DT) == {KEY}
  for i in range(n + 1):
    unseen, turned = gate_both(gate, gap_s + i * DT, d=20.0 + CLOSING * i * DT, v_rel=CLOSING)
    assert not unseen and bool(turned) is (waits and i < n), i  # leadOne may have it from the start
  assert not gate_step(gate, gap_s + (n + 1) * DT, d=20.0 + CLOSING * n * DT)


def test_a_track_that_turned_long_ago_counts_at_once_again():
  gate = VisionGate()
  assert gate_step(gate, 0.0, v_rel=RECEDING) == {KEY}
  assert gate_step(gate, 0.05, v_rel=CLOSING) == {KEY}
  for i in range(2, 40):
    assert gate_step(gate, i * DT) == {KEY}
  assert not gate_step(gate, 40 * DT, v_rel=CLOSING)


def test_a_hole_in_the_radar_is_not_time_spent_closing():
  # Codex review 12-25: gone from 0.10 s, back with one fast frame
  gate = VisionGate()
  assert gate_step(gate, 0.10) == {KEY}
  t, d = closing_for(gate, 0.15, 0.15)
  assert STEP_S < 0.18 < TRACK_GAP_S
  assert not gate_step(gate, t + 0.18, d=d + CLOSING * 0.18, v_rel=CLOSING)
  assert gate_step(gate, t + 0.23, d=d + CLOSING * 0.18) == {KEY}


def test_the_time_is_the_radar_measurements_not_the_frames():
  # Codex review 12-25: a 14 Hz radar under a 20 Hz model. A measurement used twice adds nothing, and one that never came
  # (0.143 s between two) breaks the closing off although the frames went on every 0.05 s.
  gate = VisionGate()
  for i in range(20):
    assert not gate_step(gate, i * DT, v_rel=CLOSING, d=20.0 + CLOSING * i * DT, measured=0.0)
  assert gate_step(gate, 20 * DT, d=20.0 + CLOSING * 20 * DT, measured=0.07) == {KEY}
  gate = VisionGate()
  for t, measured in ((0.0, 0.0), (0.05, 0.0), (0.1, 0.071), (0.15, 0.143), (0.2, 0.143), (0.25, 0.143), (0.3, 0.286), (0.35, 0.286), (0.4, 0.357)):
    assert not gate_step(gate, t, v_rel=CLOSING, d=20.0 + CLOSING * t, measured=measured)
  assert gate_step(gate, 0.45, d=20.0 + CLOSING * 0.45, measured=0.429) == {KEY}


@pytest.mark.parametrize("y, known", [(0.0, True), (CENTER_Y - 0.05, True), (CENTER_Y + 0.05, False)])
def test_the_middle_of_our_path(y, known):
  gate = VisionGate()
  n = round(CENTER_S / DT)
  for i in range(n):
    assert gate_step(gate, i * DT, y=y, path=PATH) == {KEY}, i
  assert (not gate_step(gate, n * DT, y=y, path=PATH)) is known
  gate = VisionGate()  # not counted through a frame out of the middle or without a path
  for i in range(n + 10):
    assert gate_step(gate, i * DT, y=y + (0.7 if i == 30 else 0.0), path=() if i == 15 else PATH) == {KEY}, i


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
  assert not gate_step(gate, 0.4, d=44.0, v_rel=10.0)


def test_it_works_above_45_kph_and_remembers_what_it_saw_below():
  gate = VisionGate()
  assert not gate_step(gate, 0.0, v_ego=SPEED_ON - 0.1)
  assert gate_step(gate, 0.05, v_ego=SPEED_ON) == {KEY}
  assert gate_step(gate, 0.10, v_ego=SPEED_OFF + 0.1) == {KEY}
  assert not gate_step(gate, 0.15, v_ego=SPEED_OFF - 0.1)
  assert not gate_step(gate, 0.20, v_ego=SPEED_ON - 0.1, prob=0.9)
  assert not gate_step(gate, 0.25, v_ego=SPEED_ON)


@pytest.mark.parametrize("age, known", [(HEALTHY_S, True), (HEALTHY_S - DT, False)])
def test_the_radar_is_believed_about_what_it_had_before_the_fault(age, known):
  gate = VisionGate()
  n = round(age / DT)
  for i in range(n):
    assert not gate_step(gate, 10.0 + i * DT, fault=False), i
  for i in range(n, n + 60):  # its age when the fault is found decides, also later
    assert (not gate_step(gate, 10.0 + i * DT)) is known, i
  gate_step(gate, 10.0 + (n + 60) * DT, fault=False)  # what it had during the fault is not from before the next one
  assert gate_step(gate, 10.0 + (n + 61) * DT) == {KEY}


def test_another_object_under_the_id_is_not_from_before_the_fault():
  gate = VisionGate()
  for i in range(60):
    assert not gate_step(gate, i * DT, fault=False), i
  assert gate_step(gate, 60 * DT, d=30.0) == {KEY}


def test_a_car_that_cannot_tell_has_no_gate():
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  controller.update(0.0, 25.0, barrier(0.0), empty_road(0.0))
  assert not controller.vision_gate.tracks


def test_the_memory_does_not_outlive_the_fault():
  controller = DPathRadarController(enable_radar_tracks=1, cut_in_sensitivity=3, production_live_tracks=False)
  controller.update(0.0, 25.0, barrier(0.0), empty_road(0.0), radar_speed_fault=True)
  controller.vision_gate.tracks[KEY].known = True
  controller.update(DT, 25.0, barrier(DT), empty_road(DT), radar_speed_fault=False)
  track = controller.vision_gate.tracks[KEY]
  assert not track.known and track.first_s == DT
