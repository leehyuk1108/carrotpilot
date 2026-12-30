"""The last step of the finder: nothing jumps, nothing comes or goes at once, and what stands on the road stays there."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.calm import Calm, FADE, NONE
from openpilot.selfdrive.carrot.road_marks.marks import RoadMarks
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG

EDGE = np.full(len(ALONG), 6.)


class Drive:
  """along a straight road, 10 m/s"""
  world, ahead = RoadMarks.world, RoadMarks.ahead

  def __init__(self, turn=0.):
    self.calm, self.pose, self.time, self.turn = Calm(), np.zeros(3), 0., turn

  def go(self, step=.1, speed=10., **told):
    self.time += step
    h = self.pose[2]
    self.pose = self.pose + (speed * step * math.cos(h), speed * step * math.sin(h), self.turn * step)
    return self.calm(road(**told), self, ALONG)

  def mark(self, x, y=0., name=1, alpha=1.):
    ring = np.array([(0, -.5), (0, .5), (3, .5), (3, -.5)]) + (x, y)
    return dict(id=name, kind='crosswalk', color='white', alpha=alpha, xy=(self.ahead(ring) * (1, -1)).round(3).ravel().tolist())

  def there(self, mark):
    """where it is in the world"""
    return self.world(*(np.array(mark['xy']).reshape(-1, 2) * (1, -1)).T)


def road(middle=0., edge=6., sure=1., lines=(0, 1), marks=(), posts=(), sides=(), holes=(), end=0., wide=3.5):
  y = np.broadcast_to(np.asarray(middle, float), ALONG.shape)
  return dict(center=np.column_stack([ALONG, -y]).ravel().tolist(), laneWidth=wide, marks=list(marks), posts=list(posts), sides=list(sides), roadEnd=end,
              leftEdge=(EDGE * edge / 6).tolist(), rightEdge=EDGE.tolist(), leftEdgeAlpha=(EDGE * 0 + sure).tolist(), rightEdgeAlpha=(EDGE * 0 + 1.).tolist(),
              lines=[dict(place=k, style='solid', color='white', alpha=1., edge=False) for k in lines], open=list(holes), leftOpen=[], rightOpen=[])


def nothing(sides=()):
  return dict(sides=list(sides), roadEnd=0., lines=[], center=[], open=[], marks=[], posts=[], laneWidth=0., leftOpen=[], rightOpen=[])


def middle(said):
  return -np.array(said['center'][1::2])


def test_what_does_not_jump_goes_out_as_it_is():
  drive = Drive()
  for n in range(20):
    told = dict(middle=.02 * n, marks=[drive.mark(40)], holes=[30 - n, 36 - n])
    said = drive.go(**dict(told, marks=[]))
    assert said['center'] == pytest.approx(road(**told)['center'], abs=1e-3)
    assert said['lines'] == road()['lines'] and said['leftEdge'] == road()['leftEdge']


def test_the_way_goes_over_to_a_new_one_little_by_little():
  drive = Drive()
  drive.go()
  far = .01 * np.maximum(ALONG, 0) ** 1.2
  shown = [middle(drive.go(middle=far)) for _ in range(40)]
  steps = np.abs(np.diff([np.zeros(len(ALONG)), *shown], axis=0))
  assert (steps <= np.maximum(.1 + .005 * np.maximum(ALONG, 0), .2 * far.max()) + .02).all() and np.abs(shown[-1] - far).max() < .01


def test_from_the_next_lane_the_road_stays_where_it_is():
  """The lane changes in one look, and the drawing not at all: only the places are counted anew."""
  drive = Drive()
  drive.go(middle=-1.7, edge=6.)
  said = drive.go(middle=1.8, edge=6., lines=(1, 2))
  assert np.abs(middle(said) - 1.8).max() < .15 and [line['place'] for line in said['lines']] == [1, 2] and {line['alpha'] for line in said['lines']} == {1.}


@pytest.mark.parametrize('turn', [0., .3])
def test_a_mark_stays_on_the_ground_and_is_not_there_at_once(turn):
  drive, alphas = Drive(turn), []
  drive.go(speed=0.)
  for n in range(30):
    drive.go(step=0., marks=[])
    said = drive.go(marks=[drive.mark(30)] if n < 15 else [])
    # told by the pose of before this step: it slides by one step, no more
    alphas.append(said['marks'][0]['alpha'] if said['marks'] else 0.)
  assert np.abs(np.diff([0., *alphas])).max() <= FADE + 1e-6 and max(alphas) == 1. and alphas[-1] == 0.


def test_a_mark_found_elsewhere_moves_there_and_does_not_leap():
  drive = Drive()
  drive.go(speed=0., marks=[drive.mark(30)])
  places = []
  for _ in range(30):
    said = drive.go(speed=0., marks=[drive.mark(32)])
    places.append(drive.there(said['marks'][0])[0, 0])
  steps = np.diff([30., *places])
  assert steps.max() < .45 and steps.min() > -1e-3 and places[-1] == pytest.approx(32, abs=.01)


def test_no_longer_told_it_fades_where_it_stood():
  drive = Drive()
  drive.go(marks=[drive.mark(30)])
  said = drive.go()
  assert said['marks'][0]['alpha'] == pytest.approx(1 - FADE) and said['marks'][0]['kind'] == 'crosswalk'
  for _ in range(5):
    said = drive.go()
  assert said['marks'] == [] and drive.calm.things['marks'] == {}


def test_a_line_and_a_kerb_come_and_go_slowly():
  drive = Drive()
  drive.go(sure=0.)
  said = drive.go(lines=(0, 1, 2), sure=1., edge=8.)
  assert {line['place']: line['alpha'] for line in said['lines']} == {0: 1., 1: 1., 2: FADE}
  assert max(said['leftEdgeAlpha']) == FADE and said['leftEdge'][5] == 8.          # nobody saw where it was before
  said = drive.go(lines=(1, 2), edge=6.)
  assert {line['place']: line['alpha'] for line in said['lines']} == {0: .8, 1: 1., 2: .4} and 7. < said['leftEdge'][5] < 8.
  for _ in range(5):
    said = drive.go(lines=(1, 2))
  assert [line['place'] for line in said['lines']] == [1, 2]


def test_a_gap_in_the_lines_opens_from_its_middle_and_closes_there():
  drive, wide = Drive(), []
  drive.go(speed=0.)
  for n in range(16):
    said = drive.go(speed=0., holes=[30., 37.] if n < 8 else [])
    wide.append(said['open'][1] - said['open'][0] if said['open'] else 0.)
    assert not said['open'] or np.mean(said['open']) == pytest.approx(33.5)
  assert wide[7] == pytest.approx(7) and wide[-1] == 0 and np.abs(np.diff([0., *wide])).max() <= 2.5


def test_the_end_of_the_road_comes_from_afar():
  drive = Drive()
  drive.go(speed=0.)
  ends = [drive.go(speed=0., end=50.)['roadEnd'] for _ in range(20)]
  assert ends[0] > 75 and ends[-1] == 50. and all(a >= b for a, b in zip(ends, ends[1:], strict=False))
  back = [drive.go(speed=0.)['roadEnd'] for _ in range(20)]
  assert back[0] < 65 and back[-1] == 0. and drive.calm.end.at == NONE


def test_the_side_road_is_eased_too_and_is_told_without_a_way():
  drive = Drive()
  side = dict(id=2, alpha=1., near=[20., 6., 20., 30.], far=[30., 6., 30., 30.], centerLine=True, inner=[])
  assert drive.go(speed=0., sides=[side])['sides'] == [side]
  drive.time += .1
  said = drive.calm(nothing([dict(side, near=[24., 6., 24., 30.])]), drive, ALONG)
  assert 20.2 < said['sides'][0]['near'][0] < 21.5 and said['center'] == [] and said['roadEnd'] == 0.
  drive.time += .1
  said = drive.calm(nothing(), drive, ALONG)
  assert said['sides'][0]['alpha'] == .8


@pytest.mark.parametrize('speed', [10., -2.])
def test_what_is_where_no_line_is_stays_on_the_ground(speed):
  drive = Drive()
  drive.go(speed=0., holes=[20., 25.])
  for n in range(1, 8):
    at = 20. - .1 * speed * n
    said = drive.go(speed=speed, holes=[at, at + 5])
    assert said['open'] == pytest.approx([at, at + 5], abs=.02)


def test_the_end_of_the_road_goes_by_the_car():
  """Nothing is the word for none. It is no place."""
  drive, ends = Drive(), []
  drive.go(speed=0., end=6.)
  for n in range(1, 12):
    ends.append(drive.go(end=round(6. - n, 2) or .01)['roadEnd'])
  assert ends == pytest.approx([5., 4., 3., 2., 1., 0., -1., -2., -3., -4., -5.], abs=.02) and 0. not in ends


@pytest.mark.parametrize('n', [1, -1])
def test_from_the_next_lane_the_kerbs_stay_where_they_are(n):
  drive = Drive()
  drive.go(edge=9.)
  told = road(middle=3.5 * n, edge=9. - 3.5 * n, lines=(n, n + 1))
  told['rightEdge'] = (EDGE + 3.5 * n).tolist()
  drive.time += .1
  said = drive.calm(dict(told), drive, ALONG)
  assert said['leftEdge'] == pytest.approx(told['leftEdge']) and said['rightEdge'] == pytest.approx(told['rightEdge'])


def test_a_kerb_is_never_within_the_lines():
  drive = Drive()
  drive.go(edge=2.4)
  before = 2.4
  for n in range(12):                             # one more line to the left, 5.25 m from the middle
    said = drive.go(edge=5.5, lines=(-1, 0, 1))
    line, kerb = said['lines'][0], np.array(said['leftEdge'])
    assert (kerb >= 1.75 + .25 + 3.5 * line['alpha'] - .01).all() and kerb.max() - before < .9
    before = kerb.max()
  drive = Drive()
  drive.go(middle=-1.7, edge=2.4)
  shown = [2.4 - 3.5]
  for _ in range(6):                              # into a lane beyond what was told as the kerb: along with its line
    said = drive.go(middle=1.8, edge=6., lines=(0, 1))
    shown.append(min(said['leftEdge']))
  assert shown[5] >= 2. and max(np.diff(shown)) < 1.5


def test_another_road_is_told_as_it_is():
  drive = Drive()
  drive.go(marks=[drive.mark(30)], holes=[10., 20.])
  told = road(middle=-500.)
  assert drive.go(middle=-500.) == told and [line['place'] for line in drive.go(middle=-500.)['lines']] == [0, 1]


def test_after_a_gap_all_is_new():
  drive = Drive()
  drive.go(marks=[drive.mark(30)])
  drive.time += 2
  told = road(middle=5.)
  assert drive.calm(told, drive, ALONG) == told and drive.calm.things['marks'] == {}


def test_two_looks_of_one_moment_change_nothing():
  drive = Drive()
  first = drive.go(middle=0.)
  again = drive.go(step=0., middle=1.)
  assert again['center'] == pytest.approx(first['center'], abs=1e-3)


def test_what_goes_out_says_how_fast_the_ground_goes():
  """The finder's metre is not quite that of the wheels; marks and ground would drift apart on a screen that takes theirs."""
  marks = SimpleNamespace(speed=20., scale=.9, turn=.1, plan=None, signal=0,
                          road=SimpleNamespace(count=3, index=1), tidy=SimpleNamespace(tell=lambda marks: {'lines': [], 'laneWidth': 3.4}),
                          time=1., colors=SimpleNamespace(tell=lambda now, width: ([], [False, True])),
                          calm=lambda told, marks, along: told, lines=[None] * 4, counted=lambda: True)
  said = RoadMarks.message(marks)
  assert said['speed'] == pytest.approx(18.) and said['yawRate'] == .1 and said['laneCount'] == 3
  assert (said['guides'], said['leftPosts'], said['rightPosts']) == ([], False, True)
