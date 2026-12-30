"""Hatched ground, and lanes that begin or end at the side: the road is painted here, so it is known what has to be found."""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks import margins
from openpilot.selfdrive.carrot.road_marks.beside import Streak, TOP
from openpilot.selfdrive.carrot.road_marks.edges import Edge
from openpilot.selfdrive.carrot.road_marks.margins import Margin, PLACES, Step
from openpilot.selfdrive.carrot.road_marks.road import AT as road_at, Road
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, Line, Tidy

LANE, LOOK = 3.4, 4.                  # m; so many are driven from one look to the next


def stroke(off, half=.075, much=.6):
  """how much of it is seen in the map: its rims are not sharp there"""
  return much * np.clip((half + .06 - np.abs(off)) / .12, 0, 1)


class Side:
  """What is to the left of a car in the lane, or in a mirror to the right: x along the road, d from the middle of the lane"""
  def __init__(self, level=lambda x: np.zeros(np.shape(x)), hatched=None, lean=1., yellow=True, rail=0., far=45.):
    self.level, self.hatched, self.lean, self.yellow, self.rail, self.far = level, hatched, lean, yellow, rail, far

  def __call__(self, x, d, ahead):
    level = self.level(x)
    last = (level + .5) * LANE
    line = stroke(d - last)
    dashes = [stroke(d - (n + .5) * LANE) * (x % 8 < 3) * (n + .3 < level) for n in range(3)]
    paint, tint = np.max([line, *dashes], 0), .6 * line * self.yellow
    if self.hatched:
      a, b, wide = self.hatched
      within = (x > a) & (x < b) & (d > last + .15) & (d < last + .15 + wide)
      stripes = stroke((x + self.lean * (d - last)) % 2.5 - 1.25, .15, .35) * within
      paint, tint = np.maximum(paint, stripes), np.maximum(tint, .2 * stripes * self.yellow)
    if self.rail:                                 # it shines, and runs away from the road
      paint = np.maximum(paint, stroke(d - LANE / 2 - np.clip((x - 40) * self.rail, 0, LANE), .15, 1.) * (x > 40))
    return np.stack([paint, tint, 0 * paint, (ahead < self.far) * 1.], -1)


def drive(side, to=60., sign=1, known=None, start=0.):
  """how it is after each look"""
  margin = Margin(sign)
  for way in np.arange(start, to, LOOK):
    margin.move(LOOK)
    lanes = int(round(float(side.level(np.array(way + LOOK))))) if known is None else known
    margin.look(lambda x, y, way=way + LOOK: side(x + way, y * sign, x), LANE, lanes, LOOK, lambda x, n=lanes: np.full(np.shape(x), (n + .5) * LANE))
    yield way + LOOK, margin


def goes(a, b, x0, x1):
  return lambda x: a + (b - a) * np.clip((np.asarray(x, float) - x0) / (x1 - x0), 0, 1)


@pytest.mark.parametrize('sign', [1, -1])
@pytest.mark.parametrize('yellow', [True, False])
def test_hatched_ground_is_found_where_it_is(sign, yellow):
  for way, margin in drive(Side(hatched=(30., 60., 2.), yellow=yellow), 44., sign):
    pass
  at = PLACES - margin.rest + way
  assert (margin.on[(at > 34) & (at < 57)] > .6).all() and (margin.on[(at < 27) | (at > 63)] < .5).all()
  there = (at > 36) & (at < 55)
  assert np.abs(margin.inner[there] - LANE / 2 - .15).max() < .45 and np.abs(margin.outer[there] - LANE / 2 - 2.15).max() < .45
  assert margin.color == ('yellow' if yellow else 'white') and margin.begins(LANE / 2) and not margin.begins(1.5 * LANE)


def test_what_is_seen_of_a_rail_on_the_ground_is_not_hatched():
  assert not any((margin.on > .3).any() for _, margin in drive(Side(hatched=(10., 80., 2.), lean=-1.)))


def test_a_lane_has_no_hatching():
  """it would be within the lanes that are counted"""
  side = Side(hatched=(30., 60., 2.))
  assert not any((margin.on > .3).any() for _, margin in drive(side, 44., known=2))


@pytest.mark.parametrize('sign', [1, -1])
@pytest.mark.parametrize('a, b, x0, x1', [(0, 1, 50., 66.), (0, 1, 50., 82.), (1, 2, 50., 72.), (1, 0, 50., 72.)])
def test_a_lane_that_begins_or_ends_is_found_before_we_are_there(sign, a, b, x0, x1):
  first = last = None
  for way, margin in drive(Side(goes(a, b, x0, x1)), 60., sign, known=a):
    if margin.step and first is None:
      first = way
    last = margin.step or last
  assert first is not None and first < (x0 + x1) / 2 - 2
  assert (last.a, last.b) == (a, b) and abs(last.middle + 60. - (x0 + x1) / 2) < 5


@pytest.mark.parametrize('side', [Side(), Side(goes(2, 2, 0, 1)), Side(yellow=False, hatched=(20., 90., 2.)), Side(rail=.1), Side(rail=.2)])
def test_where_none_begins_there_is_none(side):
  assert not any(margin.step for _, margin in drive(side, 100.))


def test_it_is_not_judged_without_the_number_of_lanes():
  margin = Margin(1)
  side = Side(goes(0, 1, 30., 52.))
  for way in np.arange(0., 40., LOOK):
    margin.move(LOOK)
    margin.look(lambda x, y, way=way: side(x + way, y, x), LANE, None, LOOK)
  assert not margin.steps


def test_the_same_lane_does_not_begin_twice():
  margin = Margin(1)
  margin.steps = [Step(0, 1, -30., -10., 60.)]
  margin.steps[0].sure = True
  for _ in range(6):
    margin.weigh((0, 1, 5., 27.), 20., 4.)
  assert len(margin.steps) == 1 and margin.steps[0].middle == -20
  margin.move(60.)                                # far behind us: another one may begin
  margin.weigh(None, 0., 4.)
  margin.weigh((0, 1, 5., 27.), 20., 4.)
  assert [round(step.x0) for step in margin.steps] == [5]


def test_what_goes_with_the_car_is_no_lane():
  margin = Margin(1)
  for _ in range(12):
    margin.move(6.)
    margin.weigh((0, 1, 5., 37.), 12., 6.)
    assert not any(step.looks > 9 for step in margin.steps)


def test_it_lies_still_on_the_road_and_begins_at_the_line():
  line, places = (lambda x: np.full(np.shape(x), LANE / 2)), {}
  for way, margin in drive(Side(hatched=(20., 70., 2.)), 40.):
    for _ in range(4):
      margin.tell(line, .1)
    names, alpha, rings = margin.pieces()
    assert len(names) == len(alpha) == len(rings) and np.isfinite(rings).all()
    if len(rings):
      assert rings[..., 1].min() > LANE / 2 and rings[..., 1].max() < LANE / 2 + 3.
    for name, share, ring in zip(names, alpha, rings, strict=True):
      if share > .5 and name[0] == 'stripe':
        places.setdefault(name, []).append(ring[0, 0] + way)
  assert len(places) > 10 and max(np.ptp(v) for v in places.values()) < .02
  assert margin.reach(np.array([10.]), np.array([LANE / 2]))[0] == pytest.approx(LANE / 2 + 2.3, abs=.5)


def test_its_far_side_is_one_even_line_however_uneven_it_was_seen():
  margin, chance = Margin(1), np.random.default_rng(1)
  margin.on[20:70], margin.inner[:] = 1., LANE / 2
  steps, turns, moved, was = [], [], [], {}
  for n in range(60):
    margin.outer[:] = LANE / 2 + 1.5 + .03 * (np.arange(len(margin.outer)) + n * .7) + chance.normal(0, .15, len(margin.outer))
    margin.tell(lambda x: np.full(np.shape(x), LANE / 2), .1)
    names, alpha, rings = margin.pieces()
    rim = {k: ring for (what, k), ring, share in zip(names, rings, alpha, strict=True) if what == 'rim' and share > .1}
    for k in rim.keys() & {k - 1 for k in rim}:
      steps.append(np.abs(rim[k][[1, 2]] - rim[k + 1][[0, 3]]).max())
      turns.append(abs(np.ptp(rim[k][:2, 1]) * np.sign(rim[k][1, 1] - rim[k][0, 1]) - (rim[k + 1][1, 1] - rim[k + 1][0, 1])) / 5)
    if n > 20:
      moved += [np.abs(rim[k] - was[k] + (.7, 0.)).max() for k in rim.keys() & was.keys()]
    was = rim
    margin.move(.7)
  assert len(steps) > 200 and max(steps) < 1e-6 and max(turns) < .04 and max(moved) < .1


def test_not_even_its_ends_reach_into_our_lane():
  margin = Margin(1)
  margin.on[20:50], margin.inner[20:50], margin.outer[20:50] = 1., LANE / 2, LANE / 2 + 2      # and nothing is known beyond them
  for _ in range(20):
    margin.tell(lambda x: np.full(np.shape(x), LANE / 2), .1)
    _, alpha, rings = margin.pieces()
    assert len(rings) and rings[..., 1].min() > LANE / 2 and rings[..., 1].max() < LANE / 2 + 3
    margin.move(.7)


def test_it_has_a_near_side_of_its_own_only_where_it_is_away_from_the_line():
  margin = Margin(1)
  for a, b, off in ((20, 42, 0.), (50, 72, LANE)):
    margin.on[a:b], margin.inner[a:b], margin.outer[a:b] = 1., LANE / 2 + off, LANE / 2 + off + 2
  for _ in range(20):
    margin.tell(lambda x: np.full(np.shape(x), LANE / 2), .1)
  names, alpha, rings = margin.pieces()
  own, beside = ([(ring[:, 0].mean(), ring[:, 1].mean()) for name, share, ring in zip(names, alpha, rings, strict=True) if name[0] == what and share > .5]
                 for what in ('inner', 'rim'))
  assert own and min(x for x, _ in own) > PLACES[46] and min(y for _, y in own) > LANE
  assert min(x for x, _ in beside) < PLACES[30]                                    # and there it has only that beyond the line


def test_more_lanes_than_are_looked_at_are_no_trouble():
  for known in (4, 6):
    for _, margin in drive(Side(level=lambda x: np.full(np.shape(x), 4.)), 24., known=known):
      margin.tell(lambda x: np.full(np.shape(x), LANE / 2), .1)
      assert not margin.steps


def test_it_comes_and_goes_slowly():
  margin = Margin(1)
  margin.on[20:60], margin.inner[:], margin.outer[:] = 1., LANE / 2, LANE / 2 + 2
  line = lambda x: np.full(np.shape(x), LANE / 2)  # noqa: E731
  shown = []
  for _ in range(8):
    margin.tell(line, .1)
    shown.append(margin.shown[30])
  assert np.diff([0., *shown]).max() < .21 and shown[-1] == 1.
  margin.on[:] = 0.
  margin.tell(line, .1)
  assert .75 < margin.shown[30] < 1.


def test_in_the_next_lane_it_is_as_much_farther_off():
  margin = Margin(1)
  margin.steps, margin.inner[:] = [Step(0, 1, 5., 20., 50.), Step(2, 3, 5., 20., 50.)], 2.
  margin.aside(1, LANE)
  assert [(step.a, step.b) for step in margin.steps] == [(1, 2)] and margin.inner[0] == 2. + LANE


# ---- what comes out of it ----
def test_a_line_tells_from_where_to_where_it_is_and_how_it_bends():
  line = Line(('solid', 'yellow', True))
  assert line.told() == {}
  line.begin, line.bends = 20., (5., 25., 0., 3.4)
  assert line.told() == dict(begin=20., end=1000., bends=[5., 25., 0., -3.4])      # to the right is positive there
  line.move(12.)
  assert line.told() == dict(begin=8., end=1000., bends=[-7., 13., 0., -3.4])
  line.move(30.)
  assert 'begin' not in line.told()               # long behind us
  line.begin, line.end = None, 10.
  assert line.told()['begin'] == -1000. and line.told()['end'] == 10.


def test_the_kerb_is_beyond_the_line_wherever_that_goes():
  edge = Edge()
  x = np.linspace(0., 100., 33)
  for _ in range(30):
    edge.move(1.)
    edge.see(x, np.full(33, 2.), .3, goes(1.7, 5.1, 20., 40.), False)
  far, _ = edge.tell(ALONG, goes(1.7, 5.1, 20., 40.), .1)
  assert (far >= goes(1.7, 5.1, 20., 40.)(ALONG) + .2).all() and far[ALONG == 0.][0] < 2.6


@pytest.mark.parametrize('side, n, was, now', [(0, 1, (2, 1), (3, 2)), (1, 2, (2, 1), (3, 1)), (0, 0, (3, 2), (2, 1)), (1, 0, (3, 2), (2, 2))])
def test_the_lanes_are_counted_anew_beside_the_place_where_one_begins(side, n, was, now):
  road = Road(None)
  road.sides.told, road.sides.sure, road.sides.scores[side] = [was[1] - 1, was[0] - was[1]], [True, True], np.zeros(6)
  assert (road.count, road.index) == was
  road.sides.scores[side][n] = -5.                # all the paint speaks against it
  road.sides.passed(side, n)
  assert (road.count, road.index) == was and road.sides.doubtful(side, 0.)     # but nobody is to go by that
  sides = copy.deepcopy(road.sides)
  for _ in range(5):                              # until there was enough paint to see again, however far that is
    sides.goes(8.)
  assert sides.doubtful(side, 0.) and sides.told[side] is not None
  chain = [(1.6, Streak(1.6, .6, .4, .95, 0.))] + [(1.6 + 3.2 * k, None) for k in range(1, TOP + 1)]
  for doubtful in (True, True, True, False):
    sides.add(6., 3.2, [chain, chain], [(2., .5)] * 2, [], [(9., 0., 0.)] * 2, [])
    assert (sides.asks[side] > 0) == doubtful
  road.sides.scores[side][n] = -1.
  road.sides.passed(side, n)
  assert road.sides.told == [now[1] - 1, now[0] - now[1]] and road.count == 0      # nobody is sure of it before it is seen


def test_behind_a_crossing_all_that_is_beside_our_lane_is_seen_anew():
  road, at = Road(None), road_at
  road.here = [1.5 * LANE, LANE / 2, -LANE / 2, -1.5 * LANE]
  for v in (road.paint, road.tint, road.known):
    v[:] = 1.
  road.beyond()
  for v in (road.paint, road.tint, road.known):
    assert (v[np.abs(at) < LANE / 2 + .7] == 1.).all() and (v[np.abs(at) > LANE / 2 + .9] < .3).all()      # and not only at the model's four lines


@pytest.mark.parametrize('off', [-.09, -.04, .04, .09])
def test_while_we_change_lanes_the_lines_tell_which_way_the_road_runs(off):
  tidy, side = Tidy(), Side(goes(1, 1, 0, 1))
  tidy.middle, tidy.width = off * ALONG, LANE

  def read(p):
    x, y = p[:, 0], p[:, 1]
    left, right = side(x, np.maximum(y, 0), x), side(x, np.maximum(-y, 0), x)
    return np.where((y > 0)[:, None], left, right)
  marks = SimpleNamespace(core=1, world=lambda x, y: np.stack([x, y], -1).reshape(-1, 2), read=read)
  for _ in range(12):
    tidy.straighten(marks, .25)
  assert np.abs(tidy.middle[ALONG <= 40]).max() < .3
  tidy.middle = off * ALONG
  marks.read = lambda p: np.zeros((len(p), 4))    # there is nothing painted
  tidy.straighten(marks, .25)
  assert np.array_equal(tidy.middle, off * ALONG)


def test_it_is_quick_enough():
  """twice at each look"""
  import time
  *_, (way, margin) = drive(Side(goes(0, 1, 50., 72.), hatched=(10., 48., 2.)), 20.)
  side, spent = Side(), []
  for _ in range(8):
    begin = time.perf_counter()
    margin.look(lambda x, y: side(x + way, y, x), LANE, 0, 0.)
    spent.append(time.perf_counter() - begin)
  assert min(spent) < .08 and math.isfinite(margins.AT.sum())


@pytest.mark.parametrize('why', ['nothing there', 'posts'])
def test_where_none_began_none_is_told_again_soon(why):
  """The wide ground along a tunnel's wall looks like it, over and over."""
  tidy, road = Tidy(), Road(None)
  road.sides.told, road.sides.sure, road.sides.scores[0] = [1, 0], [True, True], np.zeros(6)
  marks = SimpleNamespace(lines=[SimpleNamespace(color=np.ones(3), shown={}, blank=0) for _ in range(4)])

  def begins(x, moved=0., a=1):
    tidy.margins[0].steps = [Step(a, a + 1, x, x + 20., 30.)]
    tidy.margins[0].steps[0].sure = True
    tidy.goes_over(road, marks, moved)
    return tidy.goes[0]
  step = begins(10.)
  assert step
  if why == 'posts':
    road.sides.fence[0] = 1                       # they come and go
    assert not begins(5.)
    road.sides.fence[0] = 9
  else:
    road.sides.scores[0][2] = -5.                 # all the paint speaks against it
    step.x0, step.x1 = -15., 5.
    tidy.goes_over(road, marks, 25.)
    assert tidy.goes[0] is step and step.passed
    tidy.goes_over(road, marks, 0.)
    assert not tidy.goes[0]
  assert not begins(12., 60.) and not begins(12., 60.)
  assert begins(12., 200.)                        # much farther on it may well be one
  road.sides.told[0] = 0
  assert begins(12., 0., 0).b == 1                # and another one at any time
