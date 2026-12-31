from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.atc_highway import (ANY_LINE, LEFT, MERGING, RIGHT, STAY, TYPES, Goable, HighwayAtc, goable, lane_at_point, lanes_to_go,
                                                    route_color)
from openpilot.selfdrive.carrot.lane_index import BUS_ONLY, COLOR_SHIFT, POCKET_LEFT, POCKET_RIGHT, POCKET_SHIFT, NaviLane, NaviLaneState
from openpilot.selfdrive.carrot.road_view import RoadView
from openpilot.selfdrive.controls.lib.desire_lib.highway_lane import ANY_LINE as SAME_SIDES, SIDES

DT = .05
UNKNOWN, DASHED, SOLID = -1, 0, 1


def guidance(count, lanes, distance, left=0, right=0, bus=(), ways=1, other=1, colors=None):
  """ways: the arrows on the lanes that lead on, other: on the rest"""
  pockets = [POCKET_LEFT] * left + [0] * (count - left - right) + [POCKET_RIGHT] * right
  return NaviLaneState(NaviLane(count, distance, None, -1, -1, True, False, tuple(range(count)),
                                tuple(ways << 8 | ways if i in lanes else other for i in range(1, count + 1)),
                                tuple(p << POCKET_SHIFT | (BUS_ONLY if i in bus else 0) | (colors[i - 1] << COLOR_SHIFT if colors else 0)
                                      for i, p in enumerate(pockets, 1)), 'naver'))


class Drive:
  """A car on a motorway: `go` drives on, towards a point `ahead` metres away"""
  def __init__(self, v_kph=100., highway=True):
    self.atc, self.now, self.v, self.highway = HighwayAtc(), 100., v_kph / 3.6, highway
    self.info, self.ahead, self.behind = -1, 0., 0.     # behind: how far behind the lane guidance's point it is
    self.lanes, self.view, self.estimate, self.lines, self.changing = None, None, 0, (DASHED, DASHED), 0
    self.edge, self.stock, self.left_edge, self.steering = None, None, None, True

  def go(self, metres=30.):
    side, end = STAY, metres
    while end > 0:
      sign = self.ahead - self.behind
      navi = guidance(distance=max(sign, 0.), **self.lanes) if self.lanes and sign <= 1000. else None
      side = self.atc.update(self.now, self.v, self.highway, self.info, self.ahead, navi, self.estimate, self.view, self.lines, self.changing,
                             self.edge, self.stock, self.left_edge, self.steering)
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
  assert {TYPES[LEFT], TYPES[RIGHT], MERGING, *ANY_LINE.values()} == set(SIDES) and TYPES[STAY] not in SIDES
  assert {name: SIDES[name] for name in ANY_LINE.values()} == SAME_SIDES and SAME_SIDES[ANY_LINE[LEFT]] == SIDES[TYPES[LEFT]]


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


@pytest.mark.parametrize("v_kph, at", [(58., 1000.), (76., 1000.), (107., 1070.)])
def test_an_exit_early_enough(v_kph, at):
  d = Drive(v_kph)
  d.info, d.ahead = 4, 2000.
  assert d.at(at + 60.) == STAY
  assert d.at(at - 40.) == RIGHT


def test_an_exit_from_farther_lanes_is_begun_earlier():
  d = Drive(100.)
  d.info, d.ahead, d.view, d.lines = 4, 2000., RoadView(1, 4), (SOLID, DASHED)
  assert d.at(1390.) == STAY and d.at(1290.) == RIGHT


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
  d.ahead, d.lanes, d.view, d.lines = 1200., dict(count=4, lanes=(4,)), RoadView(1, 4), (SOLID, DASHED)
  assert d.at(950.) == RIGHT
  assert d.atc.why.endswith('+3')
  d.lines = DASHED, DASHED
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
  d.go(2500.)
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


def test_any_line_only_within_a_kilometre_of_the_exit():
  d = Drive(120.)
  d.info, d.ahead, d.view, d.lines = 4, 1500., RoadView(1, 3), (SOLID, DASHED)
  seen = []
  while d.ahead > 200.:
    seen.append((d.go(20.), d.ahead, d.atc.any_line))
  asked = [(ahead, any_line) for side, ahead, any_line in seen if side == RIGHT]
  assert asked and any(any_line for _, any_line in asked)
  assert all(any_line == (ahead <= 1000.) for ahead, any_line in asked if not 950. < ahead <= 1000.)
  assert not any(any_line for side, _, any_line in seen if side == STAY)


def test_any_line_ends_with_the_request():
  d = Drive()
  d.info, d.ahead, d.view, d.lines = 4, 900., RoadView(1, 3), (SOLID, DASHED)
  assert d.go(60.) == RIGHT and d.atc.any_line
  d.info, d.ahead = -1, 0.
  assert d.go() == STAY and not d.atc.any_line
  d.info, d.ahead = 4, 900.
  d.go()
  d.highway = False
  assert d.go(400.) == STAY and not d.atc.any_line


def test_a_merge_still_waits_for_the_dashed_line():
  d = entrance()
  d.lines = (SOLID, SOLID)
  assert d.go(100.) == STAY and not d.atc.any_line
  d.lines = (DASHED, SOLID)
  assert d.go(100.) == LEFT and not d.atc.any_line
  d.info, d.ahead = 3, 700.
  assert d.go(20.) == LEFT and d.atc.near and not d.atc.any_line


def test_the_outermost_lane_unless_a_lane_is_behind_the_solid_line():
  for behind in (False, True):
    d = Drive()
    d.info, d.ahead, d.lines = 4, 900., (DASHED, SOLID)
    d.view = RoadView(lines=(DASHED, SOLID), double=(False, behind))
    assert d.go(100.) == (RIGHT if behind else STAY)


@pytest.mark.parametrize("info, ahead, near", [(4, 1300., False), (4, 900., True), (-1, 0., False), (6, 850., False), (0, 700., False)])
def test_lane_guidance_before_the_exit_is_not_the_exit(info, ahead, near):
  d = Drive()
  d.v = 0.                                      # it stands there: the distances stay
  navi = guidance(4, (4,), 800.)
  for _ in range(100):
    side = d.atc.update(d.now, 120. / 3.6, True, info, ahead, navi, 0, RoadView(3, 4, (DASHED, SOLID)), (DASHED, SOLID), 0)
    d.now += DT
  assert d.atc.any_line == (near and side == RIGHT) and (not near or side == RIGHT)


def test_farther_out_a_lane_behind_the_solid_line_changes_nothing():
  def drive(behind):
    d = Drive(120.)
    d.info, d.ahead, d.lines = 4, 1900., (DASHED, SOLID)
    d.view = RoadView(lines=(DASHED, SOLID), double=(False, behind))
    return [(d.go(20.), d.atc.outer, d.atc.pocket) for _ in range(44)]
  assert drive(False) == drive(True)


def test_near_the_exit_the_lane_behind_the_solid_line_is_found_after_all():
  d = Drive()
  d.info, d.ahead, d.lines = 4, 1500., (DASHED, SOLID)
  d.view = RoadView(lines=(DASHED, SOLID), double=(False, True))
  assert d.at(1050.) == STAY and d.atc.outer
  assert d.at(850.) == RIGHT and d.atc.any_line
  d.edge = 3.                                   # no room beside us
  assert d.go(100.) == STAY


def test_a_double_line_beside_the_outermost_lane_is_believed_only_where_the_exit_lane_may_begin():
  d = Drive()
  d.info, d.ahead, d.lines, d.view = 4, 980., (DASHED, SOLID), RoadView(3, 3, (DASHED, SOLID))
  assert d.at(900.) == STAY
  d.view = RoadView(lines=(DASHED, SOLID), double=(False, True))   # its number is lost
  assert {d.at(m) for m in range(880, 510, -20)} == {STAY} and not d.atc.any_line
  assert d.at(400.) == RIGHT and d.atc.any_line


def test_a_double_line_seen_for_a_moment_does_not_count():
  d = Drive()
  d.info, d.ahead, d.lines, d.view = 4, 480., (DASHED, SOLID), RoadView(lines=(DASHED, SOLID))
  for _ in range(6):
    d.view = replace(d.view, double=(False, True))
    d.go(20.)                                                      # .7 s
    assert not d.atc.any_line
    d.view = replace(d.view, double=(False, False))
    d.go(20.)
    assert not d.atc.any_line


def test_a_line_the_cars_own_camera_sees_dashed_is_enough_near_the_exit():
  d = Drive()                                     # 2026-12-31 20:05, at night: the Jetson saw no line for certain, the camera did all along
  d.info, d.ahead, d.lines, d.view, d.stock = 4, 980., (-1, -1), RoadView(), (DASHED, DASHED)
  assert d.go(60.) == RIGHT and d.atc.any_line
  d.stock = (DASHED, SOLID)
  d.go(60.)
  assert not d.atc.any_line
  d.view, d.stock = RoadView(3, 3), (DASHED, DASHED)      # the count goes first
  d.go(60.)
  assert not d.atc.any_line


def test_the_next_line_has_to_be_seen_anew():
  d = Drive()
  d.info, d.ahead, d.lines, d.view, d.stock = 4, 980., (-1, -1), RoadView(), (DASHED, DASHED)
  assert d.go(60.) == RIGHT and d.atc.any_line
  d.change(RIGHT)
  d.stock = (DASHED, SOLID)
  d.go(10.)
  assert not d.atc.any_line


def test_two_lanes_to_the_exit_in_time():
  """As on 2026-12-31 20:05: 76 km/h, two lanes to go, somebody beside for six seconds"""
  d = Drive(76.)
  d.info, d.ahead, d.lines, d.view, d.stock, d.lanes = 4, 1400., (-1, -1), RoadView(), (DASHED, DASHED), dict(count=4, lanes=(4,))
  while d.go(5.) != RIGHT or not d.atc.any_line:
    assert d.ahead > 950.
  for wait in (6., 0.):                           # 2 s of the lamp, the change, and 2 s until the next one may signal
    assert d.go(d.v * (2. + wait)) == RIGHT
    d.changing = RIGHT
    d.go(d.v * 5.)
    d.changing = 2 * RIGHT
    d.go(d.v * 1.5)
    d.changing = STAY
    d.go(d.v * 1.5)
  assert d.ahead > 400.


def test_merges_by_the_cars_own_camera_where_the_jetson_does_not_know():
  d = entrance()
  d.lines, d.view, d.stock = (-1, -1), RoadView(), (SOLID, SOLID)
  assert d.go(200.) == STAY
  d.v = 90. / 3.6
  assert d.go(1000.) == STAY                                       # a long ramp
  d.stock = (DASHED, SOLID)
  assert d.go(10.) == STAY
  assert d.go(40.) == LEFT and d.atc.merging
  d.lines = (SOLID, SOLID)                                         # what the Jetson sees counts more
  assert d.go(20.) == STAY and not d.atc.merging
  d.lines, d.view = (-1, -1), RoadView(colored=(True, False))
  assert d.go(20.) == STAY and not d.atc.merging


def test_does_not_merge_long_after_the_junction():
  d = entrance()
  d.lines, d.view, d.stock = (-1, -1), RoadView(), (SOLID, SOLID)
  d.go(200.)
  d.v = 90. / 3.6
  d.go(2400.)
  d.stock = (DASHED, SOLID)
  assert d.go(100.) == STAY


def test_merges_over_a_double_line_with_the_motorway_behind_it():
  def ramp(before=6.):                                             # 2026-12-31 20:07: solid beyond, dashed on our side, read as two solid ones
    d = entrance()
    d.v, d.left_edge = 90. / 3.6, before
    d.go(500.)
    d.lines, d.view, d.stock, d.left_edge = (SOLID, DASHED), RoadView(double=(True, False)), (SOLID, SOLID), 12.7
    return d
  d = ramp()
  assert d.go(20.) == STAY
  assert d.go(20.) == LEFT and d.atc.merging
  d.left_edge = None                                               # not told for a moment
  assert d.go(25.) == LEFT
  assert d.go(50.) == STAY
  for edge in (None, 7.3):                                         # one oncoming lane, and yellow that looks white
    d = ramp()
    d.left_edge = edge
    assert d.go(300.) == STAY
  d = ramp()
  d.view = RoadView(1, 2, double=(True, False))                    # the count says: nothing there
  assert d.go(300.) == STAY
  d = ramp()
  d.view = RoadView(colored=(True, False))
  assert d.go(300.) == STAY
  d = ramp()
  assert d.go(40.) == LEFT
  d.change(LEFT)
  assert d.go(300.) == STAY                                        # once
  d = ramp()
  assert d.go(40.) == LEFT
  d.view = RoadView(lines=(SOLID, DASHED))                         # a single line again
  assert d.go(1.5) == STAY and not d.atc.merging
  d = ramp()
  assert d.go(40.) == LEFT
  d.view = RoadView()                                              # not seen
  assert d.go(20.) == STAY and not d.atc.merging
  for before in (None, 10.):                                       # a middle lane of the motorway, slow past a junction
    assert ramp(before).go(300.) == STAY
  d = Drive(100.)                                                  # on the motorway itself
  d.view, d.left_edge = RoadView(double=(True, False)), 12.7
  assert d.go(300.) == STAY


def test_what_the_count_says_of_the_first_lane_counts_at_once():
  d = Drive()
  d.info, d.ahead, d.view, d.lanes = 3, 900., RoadView(3, 4), dict(count=4, lanes=(1,))
  assert d.go(60.) == LEFT and d.atc.any_line
  d.view = RoadView(1, 4)
  d.go(3.)
  assert not d.atc.any_line


def test_the_cars_own_camera_has_to_tell_it_now():
  d = entrance()
  d.lines, d.view, d.stock = (-1, -1), RoadView(), (DASHED, SOLID)
  assert d.go(60.) == LEFT and d.atc.merging
  d.stock = None
  assert d.go(3.) == STAY and not d.atc.merging


def test_no_merging_from_a_lane_of_the_motorway():
  def there(right, view=None):
    d = entrance()
    d.v, d.left_edge = 90. / 3.6, 6.
    d.go(500.)
    d.lines, d.view, d.stock, d.left_edge = (SOLID, DASHED), view or RoadView(double=(True, False)), (SOLID, right), 12.7
    return d
  assert there(SOLID).go(40.) == LEFT
  assert there(DASHED).go(300.) == STAY                             # a lane to the right, by both
  assert there(SOLID, RoadView(2, 4, double=(True, False))).go(300.) == STAY
  d = there(SOLID)
  assert d.go(40.) == LEFT
  d.view = RoadView(2, 4, double=(True, False))                     # with the first look that tells
  assert d.go(1.5) == STAY and not d.atc.merging


def test_a_double_line_makes_no_ramp():
  """The car's own camera takes it for a solid one, also while the Jetson has lost it."""
  d = Drive(60.)
  d.lines, d.view, d.stock, d.left_edge = (SOLID, SOLID), RoadView(double=(True, False)), (SOLID, SOLID), 6.
  d.go(60.)
  assert not d.atc.ramp
  d.lines, d.view = (-1, -1), RoadView()
  d.go(60.)                                                         # 3.6 s
  assert not d.atc.ramp
  d.go(60.)
  assert d.atc.ramp


def test_type_for_the_message():
  atc = HighwayAtc()
  assert atc.type == "none"
  atc._say(RIGHT, "", {RIGHT: True})
  assert atc.type == "highway right any line"
  atc._say(LEFT, "")
  assert atc.type == "highway left"
  atc.merging = True
  assert atc.type == MERGING == "highway left merging"
  atc._say(STAY, "")
  assert atc.type == "none"


def test_the_next_sign_with_the_same_lanes_asks_again():
  """2026-12-31 20:28: lanes 4 and 5 of 5 at one point, and again 610 m on. The car was in the fourth, which was the third of the five there."""
  d = settled(count=5, lanes=(4, 5))
  d.edge, d.stock, d.lines, d.view = 5.5, (DASHED, DASHED), (-1, -1), RoadView()
  d.at(200.)
  d.atc.number.value, d.atc.number.driven = 4, 0.
  assert d.at(100.) == STAY and d.atc.why == 'lane leads on'
  d.at(5.)
  d.ahead = 610.
  assert d.go(20.) == RIGHT
  assert d.atc.since_join > 1500.                                  # no junction, all the same


def test_the_outermost_lane_stays_that_at_the_next_sign():
  d = settled(count=5, lanes=(4, 5))
  d.edge, d.stock, d.lines, d.view = 3., (DASHED, SOLID), (DASHED, SOLID), RoadView(5, 5)
  assert d.at(5.) == STAY
  d.ahead = 610.
  d.view = RoadView()
  assert {d.go(5.) for _ in range(30)} == {STAY}


def test_from_one_lane_of_the_ramp_to_another_is_no_merging():
  d = entrance()
  d.lines, d.view, d.stock, d.left_edge = (-1, -1), RoadView(), (SOLID, SOLID), 7.2
  d.go(200.)
  d.stock = (DASHED, SOLID)
  assert d.go(300.) == STAY                                        # a ramp of two lanes: no need to
  d.change(LEFT)                                                   # the driver does
  d.stock = (SOLID, SOLID)
  d.v = 90. / 3.6
  d.go(900.)
  d.stock, d.left_edge = (DASHED, SOLID), 10.6
  assert d.go(100.) == LEFT                                        # and there is the motorway, 1.6 km on
  d.change(LEFT)
  assert d.go(300.) == STAY


def test_the_outermost_lane_is_not_forgotten_at_the_next_sign():
  """Nothing seen of the lines there and the edge of the road not known: no lane to the right until one is seen"""
  for lanes in ((4, 5), (5,)):
    d = settled(count=5, lanes=lanes)
    d.edge, d.stock, d.lines, d.view = 3., (DASHED, SOLID), (DASHED, SOLID), RoadView(5, 5)
    d.at(5.)
    d.ahead = 610.
    d.edge, d.stock, d.lines, d.view = None, (DASHED, UNKNOWN), (DASHED, UNKNOWN), RoadView()
    assert {d.go(5.) for _ in range(80)} == {STAY}, lanes


def test_a_wrong_echo_as_the_merging_begins_does_not_ask_for_a_second_one():
  d = entrance()
  d.lines, d.view, d.stock, d.left_edge = (-1, -1), RoadView(), (SOLID, SOLID), 7.2
  d.go(200.)
  d.v = 90. / 3.6
  d.stock, d.left_edge = (DASHED, SOLID), 10.6
  assert d.go(100.) == LEFT
  d.left_edge = 5.
  d.go(2.)
  d.change(LEFT)
  d.left_edge = 10.6
  assert d.atc.merged and {d.go(5.) for _ in range(100)} == {STAY}


def test_a_moment_without_guidance_between_two_signs_is_no_junction():
  d = settled(count=5, lanes=(4, 5))
  d.edge, d.stock, d.lines, d.view = 3., (DASHED, SOLID), (DASHED, SOLID), RoadView(5, 5)
  d.at(5.)
  lanes, d.lanes = d.lanes, None
  d.go(10.)                                                        # .4 s
  d.lanes, d.ahead = lanes, 610.
  d.go(10.)
  assert d.atc.last and d.atc.outer and d.atc.since_join > 1500.
  d.at(5.)
  d.lanes, d.view = None, RoadView()
  d.go(40.)
  assert not d.atc.last and d.atc.since_join < 60.                 # and here it was the exit


def after_the_ramp():
  """2026-12-31 20:45: lanes 2 to 5 of 6 lead on, straight ahead. By the car's own camera, beside a solid line, this was the first one"""
  d = settled(SOLID, count=6, lanes=(2, 3, 4, 5), right=1)
  d.info, d.estimate, d.stock, d.edge = -1, 1, (SOLID, SOLID), 6.7
  d.at(700.)
  d.estimate = 0
  return d


@pytest.mark.parametrize("seen", [dict(stock=(DASHED, DASHED)), dict(lines=(DASHED, DASHED)), dict(left_edge=9.)])
def test_not_the_first_lane_with_another_on_the_left(seen):
  d = after_the_ramp()
  assert d.atc.number.value == 1
  d.stock, d.lines = (UNKNOWN, DASHED), (UNKNOWN, DASHED)
  for name, value in seen.items():
    setattr(d, name, value)
  d.go(60.)
  assert {d.go(5.) for _ in range(100)} == {STAY} and d.atc.number.value == 0
  d.view = RoadView(1, 6, lines=(UNKNOWN, DASHED))                 # nor when the Jetson says so
  assert {d.go(5.) for _ in range(10)} == {STAY} and d.atc.number.value == 0


def test_the_first_lane_all_the_same():
  d = after_the_ramp()
  d.stock, d.lines, d.left_edge = (SOLID, DASHED), (SOLID, DASHED), 3.5
  assert d.at(300.) == RIGHT and '+1' in d.atc.why


def test_no_more_lanes_to_the_right_than_there_is_room_for():
  d = settled(count=5, lanes=(3, 4, 5))
  d.edge, d.view = 5.2, RoadView(2, 5)
  d.go(200.)
  assert d.atc.number.value == 0
  d.edge = 12.
  assert d.go(60.) == RIGHT and d.atc.number.value == 2


def test_what_the_driver_does_alone_is_not_counted():
  d = settled(count=6, lanes=(4, 5), right=1)
  d.estimate = 2
  d.at(850.)
  assert d.atc.number.value == 2
  d.estimate, d.steering = 0, False
  d.go(30.)
  d.steering = True
  d.go(30.)
  assert d.atc.number.value == 0


def test_a_merging_by_hand_is_one():
  d = entrance()
  d.lines, d.view, d.stock, d.left_edge = (-1, -1), RoadView(), (SOLID, SOLID), 10.6
  d.go(300.)
  d.steering, d.changing = False, LEFT
  d.go(60.)
  d.steering, d.changing = True, 0
  d.v = 90. / 3.6
  d.stock = (DASHED, SOLID)
  assert {d.go(5.) for _ in range(60)} == {STAY}


def test_a_count_there_is_no_room_for_takes_the_memory_along():
  d = settled(SOLID, count=5, lanes=(2, 3, 4), right=1)
  d.stock, d.view, d.edge = (SOLID, DASHED), RoadView(1, 5), 14.
  d.at(850.)
  assert d.atc.number.value == 1
  d.edge = 8.
  d.go(5.)
  d.view = RoadView()
  assert {d.go(5.) for _ in range(40)} == {STAY} and d.atc.number.value == 0


def test_the_drivers_lamp_alone_is_no_pocket():
  d = settled(count=5, lanes=(5,), right=1)
  d.edge, d.stock, d.lines = 3., (DASHED, SOLID), (DASHED, SOLID)
  d.at(600.)
  d.steering, d.changing = False, RIGHT
  d.go(40.)
  d.steering, d.changing = True, 0
  d.edge, d.stock, d.lines = 7., (DASHED, DASHED), (DASHED, DASHED)
  assert not d.atc.pocket and d.at(300.) == RIGHT


def test_one_far_echo_on_the_left_does_not_hide_the_first_lane():
  d = settled(SOLID, count=5, lanes=(4, 5))
  d.stock, d.lines, d.left_edge = (SOLID, DASHED), (UNKNOWN, DASHED), 3.5
  d.go(20.)
  d.left_edge = 9.
  d.go(3.)
  d.left_edge, d.estimate = 3.5, 1
  d.go(80.)
  assert d.atc.number.value == 1


# 2026-12-31 from 21:02 on, six times in one drive: the driver went into the first lane, one for buses until 21:00, and at the next sign
# the car wanted out of it.
BUS = dict(count=6, lanes=(2, 3, 4), right=2, bus=(1,))


def in_the_first(lanes, **more):
  d = Drive()
  d.ahead, d.lanes, d.view, d.lines, d.stock = 1200., lanes, RoadView(1, lanes['count'] - lanes.get('right', 0)), (SOLID, DASHED), (SOLID, DASHED)
  for name, value in more.items():
    setattr(d, name, value)
  return d


@pytest.mark.parametrize("lanes", [BUS, dict(count=4, lanes=(2, 3), right=1, bus=(1,)), dict(count=5, lanes=(2, 3), right=2, bus=(1,)),
                                   dict(count=4, lanes=(3, 4), bus=(1, 2)), dict(count=4, lanes=(1, 2, 3), right=1, bus=(1,))])
def test_a_lane_for_buses_is_not_left(lanes):
  d = in_the_first(lanes)
  assert {d.go() for _ in range(35)} == {STAY}
  d = in_the_first(lanes, view=RoadView(), estimate=1)            # by the car's own camera alone
  d.atc.since_join = 5000.
  assert {d.go() for _ in range(35)} == {STAY}


@pytest.mark.parametrize("lanes", [BUS, dict(count=5, lanes=(2, 3), right=2, bus=(1,)), dict(count=4, lanes=(2, 3, 4), bus=(1,))])
def test_nor_where_the_lane_is_not_known(lanes):
  d = in_the_first(lanes, view=RoadView(), stock=None, lines=(UNKNOWN, UNKNOWN))
  assert {d.go() for _ in range(35)} == {STAY}


def test_any_other_first_lane_is():
  d = in_the_first({**BUS, 'bus': ()})
  assert d.at(900.) == RIGHT


@pytest.mark.parametrize("lanes", [dict(count=5, lanes=(4, 5), bus=(1,)), dict(count=5, lanes=(5,), right=1, bus=(1,)),
                                   dict(count=4, lanes=(3, 4), bus=(1,)),                  # the second one does not lead on either
                                   dict(count=4, lanes=(2, 3, 4), bus=(1,), ways=2)])      # a fork: the first lane goes another way
def test_a_lane_for_buses_is_left_for_an_exit_or_fork(lanes):
  d = in_the_first(lanes)
  assert d.at(900.) == RIGHT


@pytest.mark.parametrize("behind, side", [(0., RIGHT), (400., RIGHT), (900., STAY)])
def test_and_for_an_exit_right_behind_the_sign(behind, side):
  d = in_the_first(BUS, info=4, behind=behind, ahead=1200. + behind)
  assert d.at(850. + behind) == side


def test_the_exit_itself_is_reason_enough():
  d = in_the_first(BUS, info=4)
  d.lanes = None
  assert d.at(900.) == RIGHT


@pytest.mark.parametrize("index", (2, 3, 4))
@pytest.mark.parametrize("lanes", [BUS, dict(count=6, lanes=(1, 2, 3, 4), right=2, bus=(1,)), dict(count=6, lanes=(1,), right=2, bus=(1,)),
                                   dict(count=6, lanes=(1, 2), right=2, bus=(1,))])
def test_it_never_goes_into_one(lanes, index):
  d = in_the_first(lanes, view=RoadView(index, 4), lines=(DASHED, DASHED), stock=(DASHED, DASHED))
  while d.ahead > 50.:
    if d.go() == LEFT:
      assert d.view.index > 2
      d.view = RoadView(d.view.index - 1, 4)


@pytest.mark.parametrize("lanes, info, side", [
  (dict(count=4, lanes=(2, 3, 4), bus=(1,), colors=(0, 1, 1, 0)), -1, STAY),            # all of them go the same way
  (dict(count=4, lanes=(2, 3, 4), bus=(1,), colors=(0, 1, 1, 0)), 4, RIGHT),            # the exit is just there
  (dict(count=4, lanes=(2, 3, 4), bus=(1,), colors=(0, 1, 1, 0), ways=2), -1, RIGHT),   # a fork
  (dict(count=4, lanes=(3, 4), bus=(1,), colors=(0, 0, 1, 1)), -1, RIGHT)])
@pytest.mark.parametrize("counted", (True, False))
def test_a_band_beside_a_lane_for_buses(lanes, info, side, counted):
  band = next(i for i, color in enumerate(lanes['colors']) if color)
  d = in_the_first(lanes, info=info, view=RoadView(1, 4, guides=(('pink', band),)) if counted else RoadView(guides=(('pink', band),)))
  assert d.at(850.) == side


@pytest.mark.parametrize("lanes, view, side", [
  (dict(count=2, lanes=(1, 2), bus=(1,)), RoadView(2, 2), STAY), (dict(count=2, lanes=(1, 2), bus=(1,)), RoadView(), STAY),
  (dict(count=2, lanes=(1,), bus=(1,)), RoadView(), STAY), (dict(count=2, lanes=(1, 2)), RoadView(), LEFT),
  (dict(count=4, lanes=(1, 2, 3, 4), bus=(1,)), RoadView(), LEFT), (dict(count=4, lanes=(1, 2, 3, 4), bus=(1,)), RoadView(5, 5), LEFT)])
def test_no_merging_into_a_lane_for_buses(lanes, view, side):
  d = entrance()
  d.lanes, d.ahead, d.view = lanes, 900., view
  d.lines = DASHED, SOLID
  assert d.go(40.) == side and (side == LEFT or not d.atc.merging)
