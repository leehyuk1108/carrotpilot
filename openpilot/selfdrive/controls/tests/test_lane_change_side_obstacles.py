from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.side_memory import BEHIND, MAX_SEC
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SIDE_LEAD_CLOSE_DREL, SIDE_OBJECT_MAX_DPATH, SideState

NONE = SimpleNamespace(status=False)


def lead(d_rel: float, v_rel: float, v_ego: float, d_path: float = 2.0, track_id: int = 1):
  return SimpleNamespace(
    status=True,
    dRel=d_rel,
    vRel=v_rel,
    vLead=v_ego + v_rel,
    dPath=d_path,
    radarTrackId=track_id,
  )


def settle_clear(side: SideState, frames: int = 10):
  for _ in range(frames):
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False)


class TestLaneChangeSideObstacles:
  def test_blocks_closing_side_lead_by_ttc(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(20.0, -10.0, 25.0), False, False)

    assert side.side_object_detected

  def test_allows_side_lead_pulling_away_with_gap(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(20.0, 5.0, 25.0), False, False)

    assert not side.side_object_detected

  def test_blocks_close_side_lead_even_when_pulling_away(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(5.0, 5.0, 25.0), False, False)

    assert side.side_object_detected

  @pytest.mark.parametrize("d_rel", [9.0, 11.0, 15.5])
  def test_blocks_side_lead_without_room_for_two_cars(self, d_rel):
    # past the 7.5 m same-speed gap at 90 km/h, and pulling away
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(d_rel, 2.0, 25.0), False, False)

    assert SIDE_LEAD_CLOSE_DREL >= 2 * 5.0
    assert side.side_object_detected

  def test_allows_side_lead_pulling_away_with_room_for_two_cars(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(SIDE_LEAD_CLOSE_DREL + 1.0, 2.0, 25.0), False, False)

    assert not side.side_object_detected

  def test_blocks_side_list_car_radard_did_not_pick(self):
    # radard's leadLeft only takes cars beyond 5 m with |dPath| < 3.5 m; both of these are left out of it.
    no_lead = SimpleNamespace(status=False)
    for d_rel, d_path in ((3.0, 2.6), (7.0, 4.2)):
      side = SideState("left")
      settle_clear(side)

      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(lead(d_rel, 1.0, 25.0, d_path=d_path, track_id=12),))

      assert side.side_object_detected, (d_rel, d_path)

  def test_side_list_car_closing_fast_blocks_by_ttc(self):
    side = SideState("right")
    settle_clear(side)

    closing = lead(20.0, -8.0, 25.0, d_path=-3.8, track_id=37)
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False, radar_objects=(closing,))

    assert side.side_object_detected

  def test_ignores_side_list_object_two_lanes_over(self):
    side = SideState("left")
    settle_clear(side)

    far_lane = lead(6.0, 0.0, 25.0, d_path=SIDE_OBJECT_MAX_DPATH + 0.5, track_id=12)
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False, radar_objects=(far_lane,))

    assert not side.side_object_detected

  def test_ignores_side_list_object_without_status(self):
    side = SideState("left")
    settle_clear(side)

    stale = lead(6.0, 0.0, 25.0, d_path=3.0, track_id=12)
    stale.status = False
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False, radar_objects=(stale,))

    assert not side.side_object_detected

  @staticmethod
  def lose(d_rel, v_rel, v_ego=25.0, others=(), ahead=()):
    """a car is beside us, and then the radar no longer sees it"""
    side = SideState("left")
    settle_clear(side)
    side.update_obstacles(v_ego, NONE, False, False, radar_objects=(lead(d_rel, v_rel, v_ego, d_path=3.6, track_id=12), *others), ahead_objects=ahead)
    assert side.side_object_detected
    return side

  @staticmethod
  def blocked_for(side, v_ego=25.0, objects=(), ahead=(), most=400):
    """so many frames until the lane is free"""
    for frame in range(most):
      side.update_obstacles(v_ego, NONE, False, False, radar_objects=objects, ahead_objects=ahead)
      if not side.side_object_detected:
        return frame
    return most

  @pytest.mark.parametrize("where", ["two lanes over", "in front of us", "farther ahead"])
  def test_side_list_block_clears_shortly_after_car_leaves(self, where):
    side = self.lose(15.0 if where == "farther ahead" else 12.0, 0.0)
    objects = {"two lanes over": (lead(12.0, 0.0, 25.0, d_path=SIDE_OBJECT_MAX_DPATH + .5, track_id=12),),
               "farther ahead": (lead(SIDE_LEAD_CLOSE_DREL + 2, 3.0, 25.0, d_path=3.6, track_id=12),)}.get(where, ())
    ahead = (lead(12.0, 0.0, 25.0, d_path=0.3, track_id=12),) if where == "in front of us" else ()

    # Four more model frames (0.2 s) still blocked, clear on the fifth.
    assert self.blocked_for(side, objects=objects, ahead=ahead) <= 8

  def test_car_that_the_radar_loses_beside_us_still_blocks(self):
    # Traverse 2026-12-29: 5.5 m ahead in the left lane, 1.9 m/s slower, gone from the radar; still there 2 s later, and the blind-spot
    # monitor lit after 3.6 s
    side = self.lose(5.5, -1.9)

    assert self.blocked_for(side) * DT_MDL == pytest.approx((5.5 - BEHIND) / 1.9, abs=.35)

  def test_lost_car_goes_on_at_its_speed_and_not_at_ours(self):
    side = self.lose(5.5, -1.9)

    assert self.blocked_for(side, v_ego=30.0) * DT_MDL == pytest.approx((5.5 - BEHIND) / 6.9, abs=.35)

  def test_lost_car_at_our_speed_is_not_remembered_for_ever(self):
    side = self.lose(6.0, 0.0)

    assert self.blocked_for(side) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  def test_what_stands_at_the_roadside_is_not_remembered(self):
    side = self.lose(6.0, -25.0)

    assert self.blocked_for(side) == 4

  def test_lost_car_remains_when_another_one_is_farther_ahead(self):
    side = self.lose(5.0, -1.0)

    assert self.blocked_for(side, objects=(lead(30.0, 2.0, 25.0, d_path=3.6, track_id=40),)) * DT_MDL > 5

  def test_track_id_given_to_another_car_does_not_free_the_lane(self):
    side = self.lose(5.0, -1.0)

    assert self.blocked_for(side, objects=(lead(40.0, 2.0, 25.0, d_path=3.6, track_id=12),),
                            ahead=(NONE, lead(35.0, 0.0, 25.0, track_id=12))) * DT_MDL > 5

  def test_each_of_two_lost_cars_blocks_until_it_is_behind_us(self):
    side = self.lose(4.0, -6.0)
    for frame in range(40):                                   # the second one is lost a second after the first
      objects = (lead(8.0, -4.0, 25.0, d_path=3.6, track_id=20),) if frame < 20 else ()
      side.update_obstacles(25.0, NONE, False, False, radar_objects=objects)

    assert (self.blocked_for(side) + 20) * DT_MDL == pytest.approx((8.0 - BEHIND) / 4.0, abs=.35)

  def test_another_car_that_was_there_all_the_time_is_not_the_lost_one(self):
    other = lead(9.3, 0.0, 25.0, d_path=3.6, track_id=40)
    side = self.lose(6.0, 0.0, others=(other,))
    for frame in range(100):                                  # it drives away, and the lost one is still there
      side.update_obstacles(25.0, NONE, False, False, radar_objects=(lead(9.3 + .2 * frame, 4.0, 25.0, d_path=3.6, track_id=40),))
      assert side.side_object_detected, frame

  def test_corner_radar_that_sees_it_beside_us_at_no_distance_does_not_free_the_lane(self):
    side = self.lose(5.0, -1.0)

    assert self.blocked_for(side, objects=(lead(0.0, -1.0, 25.0, d_path=3.6, track_id=12),)) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  @pytest.mark.parametrize("speed", [1.5, 2.0])
  def test_slow_car_is_remembered(self, speed):
    side = self.lose(6.0, speed - 10.0, v_ego=10.0)

    assert self.blocked_for(side, v_ego=10.0) * DT_MDL == pytest.approx((6.0 - BEHIND) / (10.0 - speed), abs=.35)

  def test_car_that_moves_into_our_lane_is_forgotten_even_while_it_is_still_in_the_side_list(self):
    side = self.lose(12.0, 0.0)
    both = lead(12.0, 0.0, 25.0, d_path=2.0, track_id=12)
    for _ in range(6):
      side.update_obstacles(25.0, NONE, False, False, radar_objects=(both,), ahead_objects=(NONE, both))

    assert self.blocked_for(side) == 4

  @pytest.mark.parametrize("wrong", ["in our lane", "two lanes over", "at no distance in our lane", "no number"])
  def test_one_wrong_look_does_not_free_the_lane(self, wrong):
    side = self.lose(6.0, 0.0)
    d_path, d_rel = {"two lanes over": 5.5, "no number": float("nan")}.get(wrong, 0.4), 0.0 if "no distance" in wrong else 6.0
    seen = lead(d_rel, 0.0, 25.0, d_path=d_path, track_id=12)
    ahead = "in our lane" in wrong
    side.update_obstacles(25.0, NONE, False, False, radar_objects=() if ahead else (seen,), ahead_objects=(seen,) if ahead else ())

    assert self.blocked_for(side) * DT_MDL > MAX_SEC - 1

  def test_car_in_our_lane_is_not_the_lost_one_although_it_is_near_and_in_the_side_list(self):
    side = self.lose(6.0, 0.0)
    both = lead(9.0, 0.0, 25.0, d_path=2.0, track_id=40)
    for _ in range(100):
      side.update_obstacles(25.0, NONE, False, False, radar_objects=(both,), ahead_objects=(both,))
    assert self.blocked_for(side) > 20

  @pytest.mark.parametrize("d_rel, d_path, gap", [(10.0, 1.875, 5), (10.0, 3.6, 5), (6.5, 3.6, 10), (6.5, 0.3, 10)])
  def test_another_car_that_gets_the_track_id_after_a_gap_is_not_the_lost_one(self, d_rel, d_path, gap):
    # Also when it only looks like one in the next lane for a moment, or shows up in the very frame after the time that the id counts for.
    side = self.lose(6.0, 0.0)
    assert self.blocked_for(side, most=gap) == gap
    other = lead(d_rel, 3.0 if gap == 10 else 0.0, 25.0, d_path=d_path, track_id=12)
    ours = d_path < SIDE_OBJECT_MAX_DPATH / 3
    for _ in range(3):
      side.update_obstacles(25.0, NONE, False, False, radar_objects=() if ours else (other,), ahead_objects=(other,) if ours else ())

    assert self.blocked_for(side) * DT_MDL > MAX_SEC - 1.5

  def test_car_that_was_in_our_lane_all_the_time_is_not_the_lost_one(self):
    ours = lead(9.0, 0.0, 25.0, d_path=1.75, track_id=40)
    side = self.lose(6.0, 0.0, ahead=(ours,))
    for _ in range(2):                            # it sways a little
      side.update_obstacles(25.0, NONE, False, False, radar_objects=(lead(9.0, 0.0, 25.0, d_path=1.85, track_id=40),))

    assert self.blocked_for(side, ahead=(ours,)) * DT_MDL > MAX_SEC - 1

  def test_short_looks_elsewhere_do_not_add_up(self):
    side = self.lose(6.0, 0.0)
    elsewhere = lead(6.0, 0.0, 25.0, track_id=12)
    for _ in range(5):
      for ahead in ((elsewhere,), (elsewhere,), ()):
        side.update_obstacles(25.0, NONE, False, False, ahead_objects=ahead)

    assert self.blocked_for(side) * DT_MDL == pytest.approx(MAX_SEC - 15 * DT_MDL, abs=.35)

  def test_car_that_is_missed_for_one_look_is_not_the_lost_one(self):
    other = lead(17.5, 0.0, 25.0, d_path=3.6, track_id=40)
    side = self.lose(14.0, 0.0, others=(other,))
    side.update_obstacles(25.0, NONE, False, False, radar_objects=(lead(14.0, 0.0, 25.0, d_path=3.6, track_id=12),))

    assert self.blocked_for(side, objects=(other,)) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  def test_track_id_of_the_lost_car_in_our_lane_farther_ahead_is_another_car(self):
    side = self.lose(6.0, 0.0)

    assert self.blocked_for(side, ahead=(lead(13.0, 10.0, 25.0, track_id=12),)) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  def test_track_id_of_the_lost_car_in_our_lane_is_another_car_also_when_that_comes_near(self):
    side = self.lose(6.0, 0.0)
    for frame in range(100):                      # it is 7.5 m ahead in the end
      side.update_obstacles(25.0, NONE, False, False, ahead_objects=(lead(15.0 - .075 * frame, -1.5, 25.0, track_id=12),))

    assert (100 + self.blocked_for(side)) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  def test_track_id_of_the_lost_car_on_the_other_side_is_another_car(self):
    side = self.lose(6.0, 0.0)
    there = lead(14.0, -1.5, 25.0, d_path=-3.6, track_id=12)
    side.update_obstacles(25.0, NONE, False, False, other_objects=(there,))
    for frame in range(99):                       # and then it comes into our lane, 6.6 m ahead in the end
      side.update_obstacles(25.0, NONE, False, False, ahead_objects=(lead(14.0 - .075 * frame, -1.5, 25.0, track_id=12),))

    assert (100 + self.blocked_for(side)) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  def test_car_that_comes_back_under_another_id_does_not_block_any_longer(self):
    # which of the lost ones it is cannot be told for certain: the place where that must be is heeded, too, but only as long as without it
    side = self.lose(6.0, 0.0)
    for _ in range(20):
      side.update_obstacles(25.0, NONE, False, False)
    away = (lead(SIDE_LEAD_CLOSE_DREL + 4, 4.0, 25.0, d_path=3.6, track_id=55),)

    assert (20 + self.blocked_for(side, objects=away)) * DT_MDL == pytest.approx(MAX_SEC, abs=.35)

  def test_what_has_no_track_id_is_heeded_while_it_is_seen(self):
    side = SideState("left")
    nameless = (lead(12.0, 0.0, 25.0, d_path=3.6, track_id=-1),)
    for _ in range(100):
      side.update_obstacles(25.0, NONE, False, False, radar_objects=nameless)
    assert side.side_object_detected and not side.memory.cars

    assert self.blocked_for(side) == 4

  def test_receding_close_track_releases_bsd_hold_early(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    released_at = None
    for frame in range(35):
      d_rel = 4.0 + frame * 0.45
      receding = lead(d_rel, 9.0, 25.0, track_id=1661)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(receding,))
      if side.bsd_hold_counter == 0 and released_at is None:
        released_at = d_rel
        assert not side.side_object_detected

    # Released as soon as the car is past the close zone, before the 2 s hold would run out.
    assert released_at is not None
    assert SIDE_LEAD_CLOSE_DREL < released_at < SIDE_LEAD_CLOSE_DREL + 0.5

  def test_receding_release_keeps_decay_of_car_that_just_left(self):
    # A different car seen until the frame before the BSD release keeps its usual decay (Codex review 2026-12-03).
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    released_frame = None
    for frame in range(32):
      receding = lead(4.0 + frame * 0.45, 9.0, 25.0, d_path=4.2, track_id=1661)
      closing = lead(20.0 - (frame - 22) * 0.35, -7.0, 25.0, d_path=1.9, track_id=12) if 22 <= frame <= 26 else no_lead
      side.update_obstacles(25.0, closing, False, False, radar_objects=(receding,))
      if side.bsd_hold_counter == 0 and released_frame is None:
        released_frame = frame
      if 22 <= frame <= 30:
        assert side.side_object_detected, frame

    assert released_frame == 27
    assert not side.side_object_detected

  def test_receding_release_keeps_other_side_list_car_blocking(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(20):
      receding = lead(4.0 + frame * 0.45, 9.0, 25.0, track_id=1661)
      beside = lead(6.0, 0.0, 25.0, d_path=4.2, track_id=12)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(receding, beside))

    assert side.side_object_detected

  def test_far_receding_track_does_not_release_bsd_hold(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      far_track = lead(40.0 + frame * 0.5, 5.0, 25.0, track_id=1662)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(far_track,))

    assert side.bsd_hold_counter > 0

  def test_changing_track_ids_do_not_release_bsd_hold(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      transient = lead(4.0 + frame * 0.1, 9.0, 25.0, track_id=1700 + frame)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(transient,))

    assert side.bsd_hold_counter > 0

  def test_other_unsafe_track_prevents_early_release(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      receding = lead(4.0 + frame * 0.45, 9.0, 25.0, track_id=1661)
      closing = lead(8.0, -5.0, 25.0, track_id=1777)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(receding, closing))

    assert side.bsd_hold_counter > 0

  def test_front_track_does_not_release_bsd_hold_early(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      front_track = lead(4.0 + frame * 0.45, 9.0, 25.0, track_id=46)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(front_track,))

    assert side.bsd_hold_counter > 0

  def test_unsafe_corner_track_blocks_after_bsd_hold_expires(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    corner_track = lead(4.0, 0.0, 25.0, track_id=1661)
    for _ in range(45):
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(corner_track,))

    assert side.bsd_hold_counter == 0
    assert side.side_object_detected


class TestLaneChangeAvailabilityRelease:
  def test_legal_lane_color_releases_available_side(self):
    side = SideState("left")
    side.lane_available = True
    side.compute_lane_change_available(False, False)
    side.commit_last()

    side.compute_lane_change_available(True, False)

    assert side.lane_change_available
    assert side.lane_change_available_released

  def test_appearing_side_lane_releases_availability(self):
    side = SideState("left")
    side.compute_lane_change_available(True, False)
    side.commit_last()

    side.lane_available = True
    side.compute_lane_change_available(True, False)

    assert side.lane_change_available
    assert side.lane_change_available_released
