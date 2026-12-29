"""Boxes in a picture become places on the road: here cars that are known are looked at through the camera's own geometry."""
import itertools
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.common.transformations.camera import get_view_frame_from_road_frame
from openpilot.selfdrive.carrot.road_marks import cars as C

ROOT = Path(BASEDIR)
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'openpilot/selfdrive/carrot/cluster') if str(ROOT / part) not in sys.path]
import hud_marks  # noqa: E402
from cluster_ar import FOCAL  # noqa: E402
from cluster_roadmarks import read_message  # noqa: E402

C4, C3X = sorted(FOCAL)
STEP = .15


def camera(size=C4, nod=0.):
  return C.Camera(get_view_frame_from_road_frame(0., .03 + nod, 0., 1.3), FOCAL[size], *size)


def box(cam, x, y, size, way=0., kind='car', sure=.9):
  """as the network would tell of one whose near end is at x, y (left), who looks into that direction"""
  at = C.corners(size)
  at[:, 0] -= size[0] / 2 * (way != 0)
  c, s = math.cos(way), math.sin(way)
  at = np.stack([at[:, 0] * c - at[:, 1] * s + x + size[0] / 2 * (way != 0), at[:, 0] * s + at[:, 1] * c + y, at[:, 2]], 1)
  seen = cam.see(at)
  low, high = np.maximum(seen.min(0), 0), np.minimum(seen.max(0), (cam.width, cam.height))
  return kind, sure, *low, *high


def look(cars, cam, n, *boxes, speed=15., turn=0., way=None):
  return cars.see(100 + n * STEP, [one for one in boxes if one[4] > one[2] and one[5] > one[3]], cam, speed, turn, way)


@pytest.mark.parametrize('size', [C4, C3X], ids=str)
@pytest.mark.parametrize('x, y', [(8., 0.), (15., 3.4), (25., -3.4), (45., 3.4), (70., 0.)])
def test_a_car_is_where_it_is(size, x, y):
  cars, cam = C.Cars(), camera(size)
  if abs(y) > (x + .5) * size[0] / 2 / FOCAL[size]:
    pytest.skip('not in the picture')
  for n in range(12):
    said = look(cars, cam, n, box(cam, x + 2. * n * STEP, y, (4.6, 1.9, 1.55)))
    assert bool(said) == (n >= (1 if x > C.SUDDEN else C.SUDDEN_LOOKS['car'] - 1))      # one look may be wrong, and near us more of them
  one, = said
  assert one['kind'] == 'car' and one['x'] == pytest.approx(x + 22 * STEP, rel=.08) and one['y'] == pytest.approx(-y, abs=.35)
  assert one['speed'] == pytest.approx(17., abs=1.5) and abs(one['across']) < 1.


def test_a_nod_of_the_camera_moves_nobody_far():
  for nod in (-.005, .005):                                 # by the road alone it would be 40 m or 90 m
    cars = C.Cars()
    for n in range(6):
      said = look(cars, camera(), n, box(camera(nod=nod), 55., 0., (4.6, 1.9, 1.55)))
    assert said[0]['x'] == pytest.approx(55., rel=.12)


def test_who_crosses_fast_is_one_all_the_time():
  """15 m/s across our way: he has moved by half his length from one look to the next"""
  cars, cam, names, said = C.Cars(), camera(), set(), []
  for n in range(10):
    y = 12. - 15. * n * STEP
    said = look(cars, cam, n, box(cam, 25., y, (4.6, 1.9, 1.55), math.pi / 2), speed=0.)
    names |= {one['id'] for one in said}
  assert len(names) == 1 and said[0]['across'] == pytest.approx(15., abs=3.) and abs(said[0]['speed']) < 3.


def test_two_beside_each_other_keep_their_numbers():
  cars, cam, seen = C.Cars(), camera(), {}
  for n in range(20):
    both = [box(cam, 30. - n * .3, 3.4, (4.6, 1.9, 1.55)), box(cam, 30. + n * .3, -3.4, (4.6, 1.9, 1.55))]
    for one in look(cars, cam, n, *(both if n % 2 else both[::-1])):
      seen.setdefault(one['id'], set()).add(one['y'] > 0)
  assert len(seen) == 2 and all(len(sides) == 1 for sides in seen.values())


def test_a_lorry_and_a_person_are_told_as_such_and_a_bollard_is_not_told():
  cars, cam = C.Cars(), camera()
  for n in range(6):
    said = look(cars, cam, n, box(cam, 30., 3.4, (9., 2.4, 3.2), kind='truck'), box(cam, 14., -4., (.5, .6, 1.7), kind='ped', sure=.6),
                box(cam, 12., 4.5, (.2, .2, .9), kind='ped', sure=.6), speed=0.)
  assert {one['kind'] for one in said} == {'truck', 'ped'} and len(said) == 2
  assert next(one for one in said if one['kind'] == 'ped')['x'] == pytest.approx(14., rel=.1)


def test_one_that_is_cut_off_by_the_edge_does_not_come_nearer_or_wider():
  cars, cam, at = C.Cars(), camera(), []
  for n in range(20):                                       # we pass him, he leaves the picture on the left
    x = 14. - n * .6
    said = look(cars, cam, n, box(cam, x, 3.4, (4.6, 1.9, 1.55)), speed=15.)
    at += [(x, one['x'], one['y']) for one in said if x > 4]
  assert len(at) > 10 and all(told == pytest.approx(x, abs=.25 * x) and abs(y + 3.4) < 1.2 for x, told, y in at)


def test_who_is_lost_for_a_moment_is_the_same_and_who_is_gone_is_not():
  cars, cam = C.Cars(), camera()
  one = box(cam, 20., 0., (4.6, 1.9, 1.55))
  first = [look(cars, cam, n, one) for n in range(5)][-1][0]['id']
  assert look(cars, cam, 5) == [] and look(cars, cam, 6, one)[0]['id'] == first
  assert all(look(cars, cam, n) == [] for n in range(7, 14)) and cars.all == []
  assert all(look(cars, cam, n, one) == [] for n in (14, 15)) and look(cars, cam, 16, one)[0]['id'] != first


def test_what_the_network_is_not_sure_of_begins_nothing():
  cars, cam = C.Cars(), camera()
  assert all(look(cars, cam, n, box(cam, 30., 0., (4.6, 1.9, 1.55), sure=.4)) == [] for n in range(6))
  look(cars, cam, 6, box(cam, 30., 0., (4.6, 1.9, 1.55)))
  assert look(cars, cam, 7, box(cam, 30., 0., (4.6, 1.9, 1.55), sure=.3))      # but goes on with one


def test_a_time_that_goes_back_begins_anew():
  cars, cam = C.Cars(), camera()
  for n in itertools.chain(range(5), (-900,)):
    said = look(cars, cam, n, box(cam, 20., 0., (4.6, 1.9, 1.55)))
  assert said == [] and len(cars.all) == 1


def test_what_was_seen_goes_with_the_road_as_long_as_it_is_fresh():
  """hud_marks.Finder: the boxes come after the picture, and nothing is said of them when they are old."""
  finder, cam = hud_marks.Finder(None), camera()
  finder.view = None, get_view_frame_from_road_frame(0., .03, 0., 1.3)
  finder.model = [None] * 6
  finder.model[-2] = np.stack([np.linspace(0, 60, 33), np.zeros(33)])
  finder.marks = SimpleNamespace(time=None, speed=15., turn=0., message=lambda: dict(laneCount=0), signal=0, changes=0)
  boxes = [box(cam, 20., -3.4, (4.6, 1.9, 1.55))]
  finder.see(100., C4, boxes)                                # nothing is known of the road yet
  assert finder.others_seen == ([], None)
  for n in range(4):
    finder.marks.time = 100. + n * STEP
    finder.see(100. + n * STEP, C4, boxes)
  finder.see(100.7, (640, 480), boxes)                       # a camera that nobody knows
  others, when = finder.others_seen
  assert len(others) == 1 and when == pytest.approx(100.45)
  message = log.Event.new_message(roadMarks=dict(valid=True, timestampEof=round(100.5e9), others=others, othersEof=round(when * 1e9))).roadMarks
  message = read_message(message, 7., .1, 7.)
  assert message.others[0].x == pytest.approx(20., rel=.1) and message.others[0].y == pytest.approx(3.4, abs=.4) and message.others_t == pytest.approx(100.45)


# ---- which way he faces ----
CAR, ROAD = (4.6, 1.9, 1.55), (np.array([0., 100.]), np.array([1.75, 1.75]))      # the others drive to the left of that


@pytest.mark.parametrize('y, own, faces', [(0., 15., 1), (-3.5, 11., 1), (-3.5, 19., 1), (3.5, -13., -1), (7., -16., -1)])
@pytest.mark.parametrize('edge', [None, ROAD], ids=['unmarked', 'yellow'])
def test_he_faces_the_way_he_drives_and_does_not_turn_round(y, own, faces, edge):
  cars, cam, said = C.Cars(), camera(), []
  start = 70. if own < 0 else 25.
  for n in range(40):
    x = start + (own - 15.) * n * STEP
    if not 5 < x < 80:
      break
    one = box(cam, x, y, CAR, 0. if faces > 0 else math.pi)
    said += [(told['faces'], told['speed']) for told in cars.see(100 + n * STEP, [one], cam, 15., 0., None, edge)]
  told = [one for one, _ in said]
  assert len(told) > 5 and told[-1] == faces
  # nothing known of the road, and somebody in the lane beside us: at first he may be taken for one of ours
  assert told == [faces] * len(told) or edge is None and y == 3.5 and (np.diff(told) != 0).sum() == 1 and told.count(1) < 11
  assert said[-1][1] == pytest.approx(own, abs=4.)


def test_one_who_stands_on_the_other_side_faces_us():
  for y, faces in ((5.2, -1), (-3.5, 1)):
    cars, cam, said = C.Cars(), camera(), []
    for n in range(20):
      said += cars.see(100 + n * STEP, [box(cam, 25., y, CAR, 0. if faces > 0 else math.pi)], cam, 0., 0., None, ROAD)
    assert said and {one['faces'] for one in said} == {faces}


def test_one_seen_from_the_side_goes_neither_our_way_nor_toward_us():
  cars, cam = C.Cars(), camera()
  for n in range(10):
    said = look(cars, cam, n, box(cam, 25., 12. - 8. * n * STEP, CAR, -math.pi / 2), speed=0.)
  assert [one['faces'] for one in said] == [0] and said[0]['across'] == pytest.approx(8., abs=2.5)


def test_the_others_are_beyond_the_yellow_line():
  center = [v for x in range(-10, 101, 5) for v in (x, .01 * x)]                   # to the right is positive
  road = dict(center=center, laneWidth=3.4, laneIndex=2, lines=[dict(place=k, color='yellow' if k == -1 else 'white', alpha=1.) for k in (-1, 0, 1)])
  x, y = C.border(road)
  assert y[x == 0.][0] == pytest.approx(1.5 * 3.4) and y[x == 100.][0] == pytest.approx(1.5 * 3.4 - 1.)
  _, y = C.border(dict(road, lines=[dict(place=0, color='yellow', alpha=1., bends=[10., 30., 0., -3.4])]))      # a lane begins on our side of it
  assert y[x == 5.][0] == pytest.approx(.5 * 3.4 - .05) and y[x == 40.][0] == pytest.approx(1.5 * 3.4 - .4)
  _, y = C.border(dict(road, lines=[]))           # by the number of our lane
  assert y[2] == pytest.approx(1.5 * 3.4)
  assert C.border(dict(road, lines=[], laneIndex=0)) is None and C.border(dict(road, center=[])) is None


# ---- how far off he is ----
def test_the_road_may_lie_lower_ahead():
  x = np.linspace(0., 100., 33)
  hill = C.lower(x, [1.3 + .015 * x, 1.3 + .015 * x], [.9, .8])
  assert np.interp(60., *hill) == pytest.approx(.9, abs=.02)
  assert C.lower(x, [x[:5]], [.9]) is None and C.lower(x, [x * np.nan, x], [.9, .9]) is None
  at = {}
  for name, known in (('known', hill), ('not', None)):
    cars, cam = C.Cars(), camera(nod=0.)
    down = camera(nod=-.015)                      # so he is lower in the picture, and seems nearer
    for n in range(8):
      said = cars.see(100 + n * STEP, [box(down, 50., 0., CAR)], cam, 15., 0., None, None, known)
    at[name] = said[0]['x']
  assert at['known'] == pytest.approx(50., rel=.08) and abs(at['known'] - 50) < abs(at['not'] - 50)


def test_where_somebody_stands_before_him_his_box_ends_but_not_he():
  boxes = np.array([(100., 100., 200., 160.), (180., 90., 330., 220.), (600., 100., 700., 160.)])
  assert C.hidden(boxes).tolist() == [[False, False, True, False], [False] * 4, [False] * 4]
  assert not C.hidden(boxes[:1]).any()
  cam, cars, places = camera(), C.Cars(), []
  for n in range(12):
    behind, before = box(cam, 30., 3.4, CAR), box(cam, 14., .6, CAR)
    cut = (*behind[:4], min(behind[4], before[2] + 2), behind[5]) if behind[4] > before[2] else behind
    places = [one for one in look(cars, cam, n, cut, before) if one['x'] > 20]
  assert places and places[0]['x'] == pytest.approx(30., rel=.15) and places[0]['y'] == pytest.approx(-3.4, abs=.8)


def test_who_is_parked_at_our_side_does_not_come_toward_us():
  """from afar his box said he came nearer twice as fast as we drive (a van at the kerb, as it was seen)"""
  cars, cam, way = C.Cars(), camera(), []
  for n, x in enumerate((94, 90, 83, 73, 71, 62, 59, 53, 49, 44, 41, 37, 36, 36, 33, 31, 29, 27, 25, 22)):
    way += [one['faces'] for one in look(cars, cam, n, box(cam, float(x), -6.4, (4.6, 1.9, 1.9)))]
  assert len(way) > 15 and set(way) == {1}


def test_one_who_was_not_so_far_off_does_not_drive_into_our_lane():
  """in a queue on the other side: as long as he was half hidden he seemed farther off, and so farther to the side"""
  cars, cam, across = C.Cars(), camera(), []
  for n, (x, y) in enumerate(((96, 23.3), (49, 12.4), (36, 9.7), (32, 8.7), (28, 8.1), (26, 8.), (24, 8.), (21, 7.8), (19, 7.8), (18, 7.9))):
    across += [one['across'] for one in look(cars, cam, n, box(cam, float(x), y, (4.6, 1.9, 1.55)))]
  assert len(across) > 6 and max(map(abs, across)) < 3.


def test_who_waits_on_our_side_of_the_border_goes_our_way():
  """where a lane for those who turn opens at our left: the others came along beyond the yellow line, he stands before it"""
  cars, cam, at = C.Cars(), camera(), np.arange(-10., 130., 5.)
  edge = at, np.full(len(at), 4.7)
  for n in range(30):
    others = [box(cam, 70. - 27. * n * STEP, 5.6, (4.6, 1.9, 1.55))] if n < 15 else []
    he = [box(cam, 75. - 10. * n * STEP, 3.1, (4.6, 1.9, 1.55))]
    said = cars.see(100 + n * STEP, others + he, cam, 10., 0., None, edge)
  one, = said
  assert one['y'] == pytest.approx(-3.1, abs=.5) and one['faces'] == 1


@pytest.mark.parametrize('place', [(57., 584., 1250., 754.), (157., 591., 1341., 755.), (25., 589., 1104., 756.)], ids=str)
@pytest.mark.parametrize('nod', [0., .0365, .07])
def test_our_own_hood_is_no_car(place, nod):
  """with the sky in it the network takes it for one at times (as it did on Dec 29)"""
  cars, cam = C.Cars(), camera(nod=nod)
  lower = float(cam.see(np.array([1e4, 0., 0.]))[1]) - 304.      # the camera looks higher or lower than it did there
  hood = 'car', .5, *(min(v + lower * (k % 2), C4[1]) for k, v in enumerate(place))
  assert all(look(cars, cam, n, hood, speed=0.) == [] for n in range(20))


def test_a_lorry_that_is_there_all_at_once_is_looked_at_for_longer():
  """a wall of glass beside us, the mouth of a tunnel. One that we have seen to come is told all the time"""
  cars, cam, size = C.Cars(), camera(), (9., 2.4, 3.2)
  at = [bool(look(cars, cam, n, box(cam, 14., 3.4, size, kind='truck'), speed=0.)) for n in range(14)]
  assert at.index(True) == C.SUDDEN_LOOKS['truck'] - 1 and all(at[at.index(True):])
  cars = C.Cars()
  at = [bool(look(cars, cam, n, box(cam, 40. - 15. * n * STEP, 3.4, size, kind='truck'))) for n in range(13)]
  assert all(at[2:])


@pytest.mark.parametrize('bus', [(655., 231., 1067., 348.), (606., 232., 1003., 349.), (523., 236., 942., 368.), (469., 236., 891., 360.)], ids=str)
def test_a_bus_that_is_seen_over_the_car_ahead_is_beyond_him(bus):
  """as one crossed there on Dec 29, 30 m ahead: its wheels are hidden, and it is longer than a lorry"""
  found = [('car', .86, 572., 304., 866., 511.), ('truck', .88, *bus)]
  ahead, other = C.Cars()._places(found, camera(nod=.0365), None, None)
  assert ahead['car'][0] == pytest.approx(7.3, abs=.6)
  assert other['truck'][0] == pytest.approx(32., abs=4.) and all(place[0] > ahead['car'][0] + 4.6 for place in other.values())
