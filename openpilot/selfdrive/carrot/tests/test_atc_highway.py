from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.atc_highway import (LEFT, RIGHT, STAY, TYPES, Goable, HighwayAtc, goable, lane_at_point, lanes_to_go,
                                                    route_color)
from openpilot.selfdrive.carrot.lane_index import COLOR_SHIFT, POCKET_LEFT, POCKET_RIGHT, POCKET_SHIFT, NaviLane, NaviLaneState
from openpilot.selfdrive.carrot.road_view import RoadView
from openpilot.selfdrive.controls.lib.desire_lib.highway_lane import SIDES

DT = .05
UNKNOWN, DASHED, SOLID = -1, 0, 1


def guidance(count, lanes, distance, left=0, right=0):
  pockets = [POCKET_LEFT] * left + [0] * (count - left - right) + [POCKET_RIGHT] * right
  return NaviLaneState(NaviLane(count, distance, None, -1, -1, True, False, tuple(range(count)),
                                tuple((1 << 8 if i in lanes else 0) | 1 for i in range(1, count + 1)),
                                tuple(p << POCKET_SHIFT for p in pockets), 'naver'))


class Drive:
  """A car on a motorway: `go` drives on, towards a point `ahead` metres away"""
  def __init__(self, v_kph=100., highway=True):
    self.atc, self.now, self.v, self.highway = HighwayAtc(), 100., v_kph / 3.6, highway
    self.info, self.ahead = -1, 0.
    self.lanes, self.view, self.estimate, self.lines, self.changing = None, None, 0, (DASHED, DASHED), 0
    self.edge = None

  def go(self, metres=30.):
    side, end = STAY, metres
    while end > 0:
      navi = guidance(distance=max(self.ahead, 0.), **self.lanes) if self.lanes and self.ahead <= 1000. else None
      side = self.atc.update(self.now, self.v, self.highway, self.info, self.ahead, navi, self.estimate, self.view, self.lines, self.changing,
                             self.edge)
      self.now, self.ahead, end = self.now + DT, self.ahead - self.v * DT, end - self.v * DT
    return side

  def at(self, metres):
    return self.go(self.ahead - metres)

  def change(self, side, over=True):
    self.changing = side
    self.go(60.)
    if over:
      self.changing = 2 * side
      self.go(20.)
    self.changing = 0


def test_the_words_mean_the_same_to_both():
  assert {TYPES[LEFT], TYPES[RIGHT]} == set(SIDES) and TYPES[STAY] not in SIDES


def test_goable():
  assert goable(None) is None and goable(guidance(3, (1, 2, 3), 500.)) is None and goable(guidance(3, (), 500.)) is None
  assert goable(guidance(6, (6,), 900., left=1, right=2)) == Goable(6, 1, 2, (6,), 900.)


def test_the_lane_at_the_point():
  go = Goable(5, 1, 1, (5,), 900.)
  assert lane_at_point(go, 0, 0) == 0
  assert lane_at_point(go, 2, 3) == 3           # three lanes now, one opens on either side
  assert lane_at_point(go, 2, 5) == 2           # they are all there
  assert lane_at_point(go, 2, 4) == 0           # one of them: which?
  assert lane_at_point(go, 2, 6) == 0
  assert lane_at_point(Goable(4, 0, 0, (3, 4), 600.), 1, 2) == 0   # two lanes of a ramp, and those of another road join before the point
  assert lane_at_point(Goable(4, 0, 1, (4,), 900.), 2, 0) == 2   # numbered from the left, nothing opens there
  assert lanes_to_go(Goable(5, 0, 0, (1, 5), 900.), 3) in (-2, 2)
  assert lanes_to_go(Goable(5, 0, 0, (4, 5), 900.), 2) == 2 and lanes_to_go(Goable(5, 0, 0, (1,), 900.), 2) == -1


@pytest.mark.parametrize("v_kph, at", [(58., 580.), (107., 1070.)])
def test_an_exit_as_early_as_the_driver_did(v_kph, at):
  d = Drive(v_kph)
  d.info, d.ahead = 4, 2000.
  assert d.at(at + 60.) == STAY
  assert d.at(at - 40.) == RIGHT


def test_not_off_the_motorway():
  d = Drive(highway=False)
  d.info, d.ahead = 4, 700.
  assert d.go(300.) == STAY


def test_the_motorway_flag_may_drop_out_for_a_moment():
  d = Drive()
  d.info, d.ahead = 4, 700.
  assert d.go() == RIGHT
  d.highway = False
  assert d.go(d.v * .8) == RIGHT
  assert d.go(d.v * 3.) == STAY


def test_too_late_for_the_exit():
  d = Drive()
  d.info, d.ahead = 4, 130.
  assert d.go(10.) == STAY


def test_waits_beside_the_exit_for_its_lane():
  d = Drive()
  d.info, d.ahead = 4, 1500.
  d.lines = DASHED, SOLID           # the outermost one
  assert d.at(600.) == STAY         # no lane there yet: an earlier exit is not ours
  d.lines = DASHED, DASHED          # one opens
  assert d.at(450.) == RIGHT
  d.changing = RIGHT
  assert d.at(300.) == STAY         # that is it
  d.changing, d.lines = 0, (DASHED, SOLID)
  assert d.at(200.) == STAY


def test_a_change_into_the_outermost_lane_is_not_one_into_the_exit():
  d = Drive()
  d.info, d.ahead, d.view = 4, 1500., RoadView(2, 3)
  assert d.at(900.) == RIGHT
  d.changing = RIGHT
  d.at(850.)
  d.view = RoadView(3, 3)           # over the line, and the change goes on for some more
  d.at(800.)
  d.changing, d.lines = 0, (DASHED, SOLID)
  assert d.at(600.) == STAY
  d.view, d.lines = RoadView(3, 4), (DASHED, DASHED)
  assert d.at(400.) == RIGHT        # the exit's own lane has opened


def test_lane_guidance_with_the_lane_known():
  d = Drive()
  d.ahead, d.lanes, d.view = 1200., dict(count=4, lanes=(4,)), RoadView(1, 4)
  assert d.at(950.) == RIGHT
  assert d.atc.why.endswith('+3')
  d.view = RoadView(4, 4)
  assert d.at(800.) == STAY and d.atc.why == 'lane leads on'
  d.view, d.lanes = RoadView(2, 4), dict(count=4, lanes=(1,))
  assert d.at(600.) == LEFT


def test_lane_guidance_with_the_lane_not_known():
  d = Drive()
  d.ahead, d.lanes = 1200., dict(count=5, lanes=(5,))
  assert d.at(900.) == RIGHT
  d.lanes = dict(count=5, lanes=(1,))         # the first lane may be for buses
  assert d.at(800.) == STAY and d.atc.why == 'lane not known'


def test_a_fork_to_the_left_only_from_the_third_lane():
  d = Drive()
  d.info, d.ahead = 3, 900.
  assert d.go() == STAY
  d.view = RoadView(3, 4)
  assert d.go() == LEFT
  d.view = RoadView(2, 4)
  assert d.go() == STAY


def entrance(v_kph=60.):
  d = Drive(v_kph)
  d.lines = SOLID, SOLID
  assert d.go(100.) == STAY
  return d


def test_merges_once_the_line_is_dashed():
  d = entrance()
  d.lines = DASHED, SOLID
  assert d.go(5.) == STAY
  assert d.go(30.) == LEFT
  d.changing = LEFT
  d.go(60.)
  d.changing = 0
  assert d.go(200.) == STAY         # once


def test_does_not_merge_without_a_reason():
  d = Drive(100.)
  d.lines = SOLID, SOLID            # a stretch of solid lines on the motorway itself, at speed
  d.go(400.)
  d.lines = DASHED, SOLID
  assert d.go(300.) == STAY
  d = entrance()
  d.lines = DASHED, DASHED          # a lane on either side: not one that ends
  assert d.go(300.) == STAY
  d = entrance()
  d.lines, d.view = (DASHED, SOLID), RoadView(1, 2)
  assert d.go(300.) == STAY
  d = entrance()
  d.go(1000.)
  d.lines = DASHED, SOLID           # too far from it
  assert d.go(300.) == STAY
  d = entrance()
  d.lines, d.info, d.ahead = (DASHED, SOLID), 4, 900.   # the next exit is ours
  assert d.go(100.) != LEFT


def test_no_view_no_lines_no_guidance():
  d = Drive()
  d.lines = UNKNOWN, UNKNOWN
  assert d.go(2000.) == STAY


def colored(navi, colors):
  """The same guidance with a band of these colors (Naver's bits) along the lanes"""
  lane = navi.current
  return NaviLaneState(replace(lane, etc_info=tuple(info | color << COLOR_SHIFT for info, color in zip(lane.etc_info, colors, strict=True))))


def test_the_color_of_the_route():
  assert route_color(None) == ('', 0.) and route_color(guidance(3, (3,), 500.)) == ('', 500.)
  assert route_color(colored(guidance(3, (3,), 500.), (0, 1, 2))) == ('green', 500.)
  assert route_color(colored(guidance(3, (2, 3), 500.), (0, 2, 2)))[0] == 'green'
  assert route_color(colored(guidance(3, (2, 3), 500.), (2, 2, 2)))[0] == ''     # those of the other lanes as well
  assert route_color(colored(guidance(3, (3,), 500.), (0, 0, 3)))[0] == ''       # two
  assert route_color(colored(guidance(3, (3,), 500.), (0, 0, 16)))[0] == ''      # blue: the Jetson does not tell it
  assert goable(colored(guidance(4, (4,), 500., right=1), (0, 0, 1, 2))) == Goable(4, 0, 1, (4,), 500.)   # the pockets are read as before
  tmap = NaviLane(3, 400, visible=True, guide_color=1)
  assert route_color(NaviLaneState(tmap)) == ('pink', 400.)
  assert route_color(NaviLaneState(replace(tmap, guide_color=3)))[0] == '' and route_color(NaviLaneState(replace(tmap, visible=False)))[0] == ''


class Painted(Drive):
  """Lane guidance for the outermost of three lanes, whose band is green"""
  def __init__(self, *guides, v_kph=100.):
    super().__init__(v_kph)
    self.info, self.ahead, self.lanes = 4, 700., dict(count=3, lanes=(3,))
    self.see(*guides)

  def see(self, *guides, index=0, count=0):
    self.view = RoadView(index, count, guides=guides)

  def go(self, metres=30.):
    side, end = STAY, metres
    while end > 0:
      side = self.atc.update(self.now, self.v, True, self.info, self.ahead, colored(guidance(distance=self.ahead, **self.lanes), (0, 1, 2)),
                             0, self.view, self.lines, self.changing)
      self.now, self.ahead, end = self.now + DT, self.ahead - self.v * DT, end - self.v * DT
    return side


def test_follows_the_band_of_the_route():
  assert Painted(('green', 1), ('pink', 0)).go() == RIGHT
  assert Painted(('green', -1)).go() == LEFT                       # the paint, not the number of the lane, says where the lane is
  d = Painted(('green', 0), ('pink', -1))
  assert d.go() == STAY and 'green' in d.atc.why
  d.see()                                                          # worn, or a car on it
  assert d.go(d.v * 2.) == STAY
  assert d.go(d.v * 3.) == RIGHT                                   # gone: by the lanes again
  d = Painted(('pink', 1))                                         # not ours
  assert d.go() == RIGHT and 'line' not in d.atc.why


def test_a_band_seen_for_a_moment_does_not_count():
  d = Painted()
  d.see(('green', 0), index=2, count=3)
  assert d.go(d.v * .3) != STAY
  assert d.go(d.v * .4) == STAY


def test_after_the_change_the_band_is_looked_for_anew():
  d = Painted(('green', 1))
  assert d.go() == RIGHT
  d.changing = RIGHT
  d.go(d.v * 4.)
  d.changing = STAY
  d.see(('green', 0))
  assert d.go() == STAY
  d.ahead = 100.
  d.see(('green', 1))
  assert d.go(20.) == STAY                                         # too late for one more


# --- what it took for wrong on the drives of 2026-12-16: nine times it wanted to the right and the driver was right to stay ---

def settled(left=DASHED, **lanes):
  d = Drive()
  d.lines = left, DASHED
  d.go(1500.)              # no junction near
  d.lanes, d.ahead = lanes, 900.
  return d


def test_stays_in_the_outermost_lane_when_its_number_is_lost():
  d = settled(SOLID, count=2, lanes=(2,))
  d.estimate = 1
  assert d.at(700.) == RIGHT
  d.change(RIGHT)
  d.estimate, d.lines = 0, (DASHED, SOLID)
  assert {d.at(m) for m in range(550, 150, -20)} == {STAY}


def test_the_solid_line_beside_an_exit_lane_is_not_the_left_edge_of_the_road():
  d = settled(SOLID, count=4, lanes=(3,), right=2)
  d.estimate = 1
  assert d.at(700.) == RIGHT
  d.change(RIGHT)
  d.estimate, d.lines = 0, (DASHED, DASHED)
  assert d.go() == RIGHT
  d.change(RIGHT)
  d.estimate, d.lines = 1, (SOLID, SOLID)     # so the car's own camera says
  assert {d.at(m) for m in range(int(d.ahead), 150, -20)} == {STAY}


def test_no_first_lane_right_of_a_dashed_line():
  d = settled(count=6, lanes=(4, 5), right=2)
  d.lines = DASHED, SOLID
  d.at(300.)
  d.estimate, d.lines = 1, (SOLID, DASHED)
  d.go()
  assert '+3' not in d.atc.why and d.atc.number.value != 1


def test_the_lanes_after_a_junction_are_others():
  d = settled(count=6, lanes=(6,), right=2)
  d.estimate, d.lines = 1, (SOLID, SOLID)
  d.at(5.)
  d.lanes, d.ahead = dict(count=4, lanes=(3, 4)), 610.    # past the exit, with no turn_info of its own
  d.go()
  assert d.atc.since_join < 50. and d.atc.number.value == 0


def test_signs_before_the_same_exit_are_no_junction():
  d = settled(count=6, lanes=(6,), right=2)
  d.at(30.)
  d.ahead = 380.
  d.go()
  assert d.atc.since_join > 1500.


def test_no_lane_fits_before_the_edge_of_the_road():
  d = settled(count=4, lanes=(4,))
  d.edge = 4.
  assert d.at(600.) == STAY and d.atc.why == 'outermost lane'
  d.edge = 8.
  assert d.at(300.) == RIGHT


def test_a_change_that_was_called_off_leaves_the_lane_not_known():
  d = settled(count=4, lanes=(4,))
  d.estimate = 3
  d.at(700.)
  d.change(RIGHT, over=False)
  d.estimate = 0
  d.go()
  assert d.atc.number.value == 0
