"""How many lanes there are beside ours, by what is painted there, by the edge of the road, by posts and by those who drive there."""
import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.beside import OUT, PLACES, SIDES, TOP, Sides, Streak, outwards, streaks

LANE = 3.2
OURS = [(9., 0., 0.)] * 2


def streak(d, kind, hue=0.):
  """as such a line looks when it is fresh"""
  s = Streak(d, .6, .4 if kind != 'none' else 0., .95 if kind == 'solid' else .5, 0.)
  s.hue, s.bright = hue, 1.6
  return s


LINES = {'dashed': ('dashed', 0.), 'yellow dashes': ('dashed', -.085), 'solid': ('solid', 0.), 'yellow': ('solid', -.2), 'blue': ('solid', .12),
         'unlit': ('solid', None)}


def look(sides, left, right, edges=None, posts=(), drive=(), ours=OURS, looks=12, way=3., light=99.):
  """left, right: the lines from our own one outwards. light: of the road; it is 10 to 20 at night"""
  chains = []
  for (_, sign), lines in zip(SIDES, (left, right), strict=True):
    at = [LANE * (k + .5) for k in range(TOP + 1)]
    chains.append([(d, streak(sign * d, *LINES[lines[k]]) if k < len(lines) and lines[k] else None) for k, d in enumerate(at)])
  edges = edges or [LANE * (len(lines) - .5) + .4 for lines in (left, right)]
  for _ in range(looks):
    sides.add(way, LANE, chains, [(e, .5) for e in edges], list(posts), ours, list(drive), light)
  return sides


@pytest.mark.parametrize('left', range(4))
@pytest.mark.parametrize('right', range(4))
def test_the_lanes_are_counted_up_to_the_solid_line(left, right):
  sides = look(Sides(), ['dashed'] * left + ['yellow'], ['dashed'] * right + ['solid'])
  assert sides.told == [left, right] and sides.sure == [True, True]
  assert [sides.line(-k) for k in range(left + 1)] == [('dashed', 'white')] * left + [('solid', 'yellow')]


@pytest.mark.parametrize('left', range(3))
@pytest.mark.parametrize('right', range(3))
def test_the_lanes_are_counted_at_night_as_well(left, right):
  assert look(Sides(), ['dashed'] * left + ['yellow'], ['dashed'] * right + ['solid'], light=12.).told == [left, right]


def test_a_line_that_is_not_seen_at_night_may_be_there():
  """by day there would be something to see of the last line, at night the edge of the road tells more"""
  day, night = (look(Sides(), ['yellow'], ['solid', None], edges=(2., 1.5 * LANE), light=light) for light in (99., 12.))
  assert night.told == [0, 1] and night.scores[1][0] < day.scores[1][0] - 1


def test_at_night_a_streak_ahead_is_found_where_nothing_is_to_be_seen_close_by():
  paint = np.zeros(PLACES[0].shape)
  paint[(np.abs(PLACES[1] - 4.8) < .08) & (PLACES[0] > 11)] = .3
  paint[(np.abs(PLACES[1] + 1.6) < .08)] = .3
  day, night = ({round(s.d, 1): s.paint for s in streaks(paint, np.ones(paint.shape, bool), dark) if s.kind} for dark in (False, True))
  assert set(night) == {-1.6, 4.8} and night[4.8] > 2 * day[4.8] and night[-1.6] == day[-1.6]


def test_the_lanes_beyond_a_yellow_line_are_not_ours():
  assert look(Sides(), ['dashed', 'yellow', 'dashed', 'dashed'], ['solid'], edges=(11., 2.)).told[0] == 1


def test_a_faded_yellow_line_is_the_last_one_when_others_come_towards_us_there():
  """it looks white in the low sun, and beyond it are the dashes of those who come"""
  lines, alone = ['dashed', 'solid', 'dashed'], ['solid']
  coming, going = [(20., 1.9 * LANE, -14.)], [(20., 1.9 * LANE, 14.)]
  assert look(Sides(), lines, alone, edges=(9., 2.), drive=coming, looks=20).told[0] == 1
  assert look(Sides(), lines, alone, edges=(9., 2.), drive=going, looks=20).told[0] >= 2


def test_one_who_stands_beside_the_road_tells_nothing_by_standing_there():
  """a car that comes towards us on the right is on a way of its own"""
  assert look(Sides(), ['yellow'], ['solid'], drive=[(20., -1.5 * LANE, -10.)], looks=20).told == [0, 0]


def test_our_own_yellow_line_is_the_last_one():
  """its color is known from close by, though this look did not see it"""
  lines = ['solid', 'dashed']
  assert look(Sides(), lines, ['solid'], edges=(5.5, 2.), ours=[(9., .9, 0.), (9., 0., 0.)]).told[0] == 0


def test_beside_a_blue_line_there_is_another_lane():
  sides = look(Sides(), ['dashed', 'blue', None], ['solid'], edges=(7.6, 2.), looks=20)
  assert sides.told[0] == 2 and sides.line(-1) == ('solid', 'blue')


def test_nobody_drives_through_posts():
  posts = [(x, LANE * .5 + .2) for x in (6., 10., 14.)]
  sides = look(Sides(), ['solid', 'solid'], ['solid'], edges=(3.6, 2.), posts=posts)
  assert sides.told[0] == 0 and sides.fence == [0, TOP]


def test_by_the_width_alone_no_lanes_are_counted():
  sides = look(Sides(), [], [], edges=(1.9, 5.1), ours=[(0., 0., 0.)] * 2)
  assert sides.told == [None, None] and sides.line(0) is None


def test_what_the_light_does_not_tell_is_left_open():
  """white lines under yellow lamps: neither yellow nor white"""
  sides = look(Sides(), ['dashed', 'unlit'], ['unlit'])
  assert sides.told == [1, 0] and sides.lines[:, 2].max() < 9.


@pytest.mark.parametrize('n', [1, -1])
def test_a_change_of_lanes_takes_all_of_it_along(n):
  sides = look(Sides(), ['dashed', 'yellow'], ['dashed', 'solid'])
  sides.changed(n)
  assert sides.told == [1 - n, 1 + n] and sides.line(-1 + n) == ('solid', 'yellow') and sides.line(2 + n) == ('solid', 'white')
  sides.changed(n)
  assert sides.told[0 if n > 0 else 1] is None     # there was no lane


def test_behind_a_crossing_it_is_counted_anew():
  sides = look(Sides(), ['dashed', 'yellow'], ['dashed', 'solid'])
  sides.beyond()
  assert sides.told == [None, None]
  assert look(sides, ['yellow'], ['dashed', 'dashed', 'solid'], looks=8).told == [0, 2]


def test_a_lane_that_begins_is_there_soon():
  sides = look(Sides(), ['yellow'], ['solid'], looks=40)
  assert sides.told == [0, 0]
  assert look(sides, ['dashed', 'yellow'], ['dashed', 'solid'], looks=9).told == [1, 1]     # 27 m


def test_streaks_are_found_where_they_are_even_when_they_lead_away():
  x, y = PLACES
  paint = np.zeros(x.shape)
  for d, lean, dashed in ((1.6, 0., False), (-1.6, 0., True), (-4.9, -.03, False)):
    paint += np.exp(-((y - d - lean * (x - 7)) / .08) ** 2) * (((x % 16) < 6) if dashed else 1.)
  found = streaks(paint, np.ones(x.shape, bool))
  assert sorted(s.d for s in found if s.paint > .3) == pytest.approx([-4.9, -1.6, 1.6], abs=.11)
  assert min(found, key=lambda s: abs(s.d - 1.6)).cover > .95 and min(found, key=lambda s: abs(s.d + 1.6)).cover < .7
  assert abs(min(found, key=lambda s: abs(s.d + 4.9)).lean + .03) < .011
  chain = outwards(found, 1, 1.6, LANE)
  assert [d for d, s in chain[:2] if s] == pytest.approx([1.6, 4.9], abs=.11) and len(chain) == TOP + 1 and len(OUT) == paint.shape[1]


def test_a_map_without_paint_has_no_streaks():
  assert streaks(np.zeros(PLACES[0].shape), np.zeros(PLACES[0].shape, bool)) == []


def test_where_there_is_nothing_to_see_for_long_nothing_is_known():
  """snow, or a yard: automatic lane changes go by the number of the lane"""
  sides = look(Sides(), ['dashed', 'yellow'], ['solid'])
  for _ in range(10):
    sides.goes(8.)
  assert sides.told == [1, 0] and all(sides.sure)
  look(sides, ['dashed', 'yellow'], ['solid'], looks=1)
  for _ in range(12):
    sides.goes(8.)
  assert sides.told == [None, None] and not any(sides.sure)


def test_nobody_is_sure_of_lanes_beyond_a_yellow_line():
  """It is broken where one may overtake, and those who come towards us have two lanes there."""
  yellow = [(9., .9, 0.), (9., 0., 0.)]
  sides = look(Sides(), ['yellow dashes', 'dashed', 'solid'], ['solid'], ours=yellow, looks=30)
  assert sides.told[0] and sides.doubtful(0, .9) and not sides.doubtful(1, 0.)
  sides = look(Sides(), ['yellow'], ['solid'], ours=yellow)
  assert sides.told == [0, 0] and sides.sure == [True, True]


@pytest.mark.parametrize('much', [.35, .49, .9])
def test_it_need_not_be_very_yellow_nor_be_seen_in_the_map(much):
  sides = look(Sides(), ['dashed', 'dashed', 'solid'], ['solid'])
  assert sides.told == [2, 0] and sides.sure == [True, True]
  assert not sides.doubtful(0, 0.) and sides.doubtful(0, much) and not sides.doubtful(1, much)     # there is no lane beyond the right one


def test_a_line_that_turns_yellow_or_blue_from_afar_is_doubted_at_once():
  """The count still takes it for a white one: between lanes they are."""
  for lines, tint in ((['yellow dashes', 'dashed', 'solid'], -.085), (['blue', 'dashed', 'solid'], .12)):
    sides = look(Sides(), ['dashed', 'dashed', 'solid'], ['solid'])
    assert not sides.tinged(0) and not sides.doubtful(0, 0.)
    look(sides, lines, ['solid'], looks=4)
    assert sides.told == [2, 0] and sides.tinged(0) and not sides.tinged(1)
    assert sides.doubtful(0, 0.) == (tint < 0)      # beyond the line of a bus lane they still go our way


@pytest.mark.parametrize('dusk', [True, False])
def test_a_yellow_line_of_the_dark_is_forgotten_in_a_bright_tunnel(dusk):
  """There no color is told. What was told by day is kept."""
  sides, chain = Sides(), lambda hue: [(1.6, streak(1.6, 'dashed', hue))] + [(LANE * (k + .5), None) for k in range(1, TOP + 1)]
  add = lambda hue, light: sides.add(3., LANE, [chain(hue)] * 2, [(9., .5)] * 2, [], OURS, [], light)
  for _ in range(5):
    add(-.4, 15. if dusk else 60.)
  assert sides.tinged(0) and sides.tinged(1)
  for _ in range(15):
    add(None, 40.)
  assert sides.tinged(0) != dusk and sides.tinged(1) != dusk


def test_one_look_at_a_yellow_line_is_enough_to_doubt_and_the_low_sun_is_not():
  sides = look(Sides(), ['dashed', 'dashed', 'solid'], ['solid'])
  for hue, doubted in ((-.05, False), (-.15, True), (-.05, True)):      # the next one may already be hidden behind somebody
    line = Streak(1.6, .6, .4, .95, 0.)
    line.hue, line.bright = hue, 1.6
    for _ in range(10 if hue == -.05 and not doubted else 1):
      sides.add(3., LANE, [[(1.6, line)] + [(LANE * (k + .5), None) for k in range(1, TOP + 1)]] * 2, [(9., .5)] * 2, [], OURS, [])
    assert sides.tinged(0) == doubted, hue


def test_a_streak_of_which_the_picture_shows_no_color_is_no_white_one():
  """Somebody drives in front of us and hides it."""
  sides = look(Sides(), ['yellow dashes', 'dashed', 'solid'], ['solid'])
  assert Streak(1.6, .6, .4, .5, 0.).color is None
  for _ in range(20):
    sides.add(3., LANE, [[(1.6, Streak(1.6, .6, .4, .5, 0.))] + [(LANE * (k + .5), None) for k in range(1, TOP + 1)]] * 2, [(9., .5)] * 2, [], OURS, [])
  assert sides.tinged(0) and not sides.pale(0)


def test_nobody_goes_by_the_number_beyond_the_next_line_when_that_is_yellow():
  sides = look(Sides(), ['dashed', 'yellow dashes', 'solid'], ['solid'], looks=20)
  assert sides.told == [2, 0] and sides.doubtful(0, 0.) and not sides.tinged(0)
  sides.changed(-1)                               # we go over to the right: they are all one lane farther
  assert sides.told[0] == 3 and sides.doubtful(0, 0.)
  assert not look(Sides(), ['dashed', 'yellow'], ['solid']).doubtful(0, 0.)      # the last one may be yellow


def test_a_white_line_in_the_low_sun_is_white_from_afar():
  assert look(Sides(), ['dashed', 'yellow'], ['solid']).pale(0) and not look(Sides(), ['yellow'], ['solid']).pale(0)
  assert not look(Sides(), ['yellow dashes', 'dashed', 'solid'], ['solid']).pale(0) and not Sides().pale(0)


def test_the_edge_alone_counts_nothing_and_does_not_keep_it_alive():
  sides = look(Sides(), ['yellow'], ['dashed', 'solid'])
  assert sides.told == [0, 1]
  for n in range(34):                             # the model still has a line, but there is no paint to be seen
    sides.goes(3.)
    look(sides, [None], [None], edges=[2., 2.], looks=1)
    assert sides.told == ([0, 1] if n < 30 else [None, None])


def test_what_is_seen_on_one_side_does_not_keep_the_other_one_alive():
  sides = look(Sides(), ['dashed', 'yellow'], ['dashed', 'solid'])
  for _ in range(31):
    sides.goes(3.)
    look(sides, [None], ['dashed', 'solid'], looks=1)
  assert sides.told == [None, 1] and sides.sure == [False, True] and not sides.of(0).any()


def test_no_lane_is_counted_beyond_posts_however_well_it_is_seen():
  posts = [(x, 1.8) for x in (6., 10., 14.)]
  sides = look(Sides(), ['solid', 'dashed', 'solid'], ['solid'], posts=posts, looks=40)
  assert sides.told == [0, 0]
  sides = look(Sides(), ['solid'], ['dashed', 'dashed', 'solid'], posts=[(x, -d) for x, d in posts], looks=40)
  assert sides.told == [0, 0]


def test_posts_are_seen_where_no_line_is():
  sides = look(Sides(), ['dashed', 'dashed', 'solid'], ['solid'])
  assert sides.told == [2, 0] and not sides.doubtful(0, 0.)
  look(sides, [None], ['solid'], posts=[(x, 1.8) for x in (6., 10., 14.)], looks=1)
  assert sides.doubtful(0, 0.) and not sides.doubtful(1, 0.)


def test_after_a_step_it_is_not_sure_until_it_is_seen():
  sides = look(Sides(), ['dashed', 'yellow'], ['solid'])
  assert sides.sure == [True, True]
  sides.scores[0] = np.array([-1.4, 0., -3., -9., -9., -9.])
  sides.passed(0, 1)
  assert sides.sure == [True, True]               # that is what it was
  sides.passed(0, 0)
  assert sides.told == [0, 0] and sides.sure == [False, True]
