"""The road camera's pictures are drawn here, of a road that is known, and what is found in them has to be that road."""
from dataclasses import replace
import hashlib
import math
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.common.transformations.camera import get_view_frame_from_road_frame

ROOT = Path(BASEDIR)
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'openpilot/selfdrive/carrot/cluster') if str(ROOT / part) not in sys.path]
import hud_marks  # noqa: E402
from cluster_ar import FOCAL, Picture  # noqa: E402
from openpilot.selfdrive.carrot.road_marks import marks  # noqa: E402
from openpilot.selfdrive.carrot.road_marks.beside import Sides  # noqa: E402
from openpilot.selfdrive.carrot.road_marks.pace import Pace  # noqa: E402

HERE = Path(marks.__file__).parent
PREBUILT = HERE / 'road_marks_aarch64.so'
ANGLES, HEIGHT, LANE, SPEED = (0., .067, .01), 1.27, 3.4, 9.
WHITE, YELLOW = (190, 128, 128), (150, 88, 146)


def alone():
  """a road of one lane"""
  sides = Sides()
  sides.told, sides.sure = [0, 0], [True, True]
  return sides


@pytest.fixture(scope='session')
def core(tmp_path_factory):
  compiler = shutil.which('clang++') or shutil.which('g++')
  if compiler is None:
    pytest.skip('no compiler')
  output = tmp_path_factory.mktemp('core') / 'core.so'
  extra = []
  if sys.platform == 'darwin':
    sdk = subprocess.check_output(['xcrun', '--show-sdk-path'], text=True).strip()
    extra = ['-isysroot', sdk, f'-I{sdk}/usr/include/c++/v1']
  subprocess.run([compiler, '-std=c++17', '-O2', '-ffast-math', '-fno-finite-math-only', '-fPIC', '-shared', *extra, str(HERE / 'core.cc'), '-o', str(output)],
                 check=True)
  return marks.library(output)


def test_the_jetsons_file_was_made_from_this_source():
  data = PREBUILT.read_bytes()
  assert data[:5] == b'\x7fELF\x02' and data[18:20] == b'\xb7\0'  # 64 bit, aarch64
  assert hashlib.sha256((HERE / 'core.cc').read_bytes()).hexdigest().encode() in data, 'core.cc has changed: run build.sh on a Jetson'
  import re
  assert max(tuple(map(int, v.split(b'.'))) for v in re.findall(rb'GLIBC_([0-9.]+)', data)) <= (2, 35)  # Ubuntu 22.04


class Road:
  """A straight road, x along it, y to the left of the middle of the car's lane: dashes to the right, a yellow double line to the left, a
  crosswalk with its stop line, and an arrow to the left in the car's lane."""
  def __init__(self, size, crosswalk=46., arrow=30., gutter=False, hatched=None, pocket=None):
    self.size, self.crosswalk, self.arrow, self.gutter, self.hatched, self.pocket = size, crosswalk, arrow, gutter, hatched, pocket
    self.yellow, self.double = YELLOW, .15      # the two lines of the double one: so far from its middle
    self.beyond, self.pale = (1e9, 0.), (150, 127, 128)      # from there on they are so far from it; and the color of the gutter
    self.bare = 1e9                             # from there on there is no line to our right
    self.overtake = False                       # one broken yellow line, and two lanes beyond it for those who come towards us
    width, height = size
    self.view = np.array([[FOCAL[size], 0, width / 2], [0, FOCAL[size], height / 2], [0, 0, 1.]]) @ get_view_frame_from_road_frame(*ANGLES, HEIGHT)
    v, u = np.mgrid[0:height, 0:width]
    ground = np.linalg.inv(self.view[:, [0, 1, 3]]) @ np.stack([u.ravel(), v.ravel(), np.ones(u.size)])
    good = (ground[2] > 0) & (ground[0] / ground[2] > 0) & (ground[0] / ground[2] < 90)
    self.at = np.flatnonzero(good)
    self.x, self.y = ground[0, good] / ground[2, good], ground[1, good] / ground[2, good]

  def picture(self, frame, t, way):
    width, height = self.size
    x, y = self.x + way, self.y
    grain = 4 * np.sin(x * 9.1) * np.sin(y * 7.3)
    full = np.tile(np.array([60, 128, 128], np.float32), (width * height, 1))
    color = np.stack([85 + grain, np.full(len(x), 127.), np.full(len(x), 128.)], 1)

    def paint(where, what):
      color[where] = what
    if self.gutter:                                        # one line, and pale concrete beside it
      paint(np.abs(y - LANE / 2) < .075, YELLOW)
      paint((y > LANE / 2 + .22) & (y < LANE / 2 + .45), self.pale)
      paint(y > LANE / 2 + .45, (60, 128, 128))
    elif self.overtake:
      paint((np.abs(y - LANE / 2) < .075) & (x % 8 < 3), self.yellow)
      paint((np.abs(y - 1.5 * LANE) < .075) & (x % 8 < 3) | (np.abs(y - 2.5 * LANE) < .075), WHITE)
    else:
      last = LANE / 2
      if self.pocket:                                      # a lane begins to the left of us
        a, b = self.pocket
        last = last + LANE * np.clip((x - a) / (b - a), 0, 1)
        paint((np.abs(y - LANE / 2) < .075) & (x > a + .8 * (b - a)) & (x % 8 < 3), WHITE)
      if self.hatched:
        a, b = self.hatched
        paint((x > a) & (x < b) & (y > last + .3) & (y < last + 2.4) & ((x + y - last) % 2.5 < .4), YELLOW)
      paint(np.abs(np.abs(y - last) - np.where(x < self.beyond[0], self.double, self.beyond[1])) < .075, self.yellow)
    for line, solid in ((-LANE / 2, False), (-1.5 * LANE, True)):
      paint((np.abs(y - line) < .075) & (solid | (x % 8 < 3)) & (x < self.bare), WHITE)
    inside = (y < LANE / 2 - .4) & (y > -1.5 * LANE + .3)
    paint((np.abs(x - self.crosswalk) < 2) & (((y + 20) % .9) < .45) & inside, WHITE)
    paint((np.abs(x - self.crosswalk + 4.5) < .2) & inside, WHITE)
    from openpilot.selfdrive.carrot.road_marks.shapes import SHAPES, inside as within
    for ring in SHAPES['left']:
      paint(within(ring, x - self.arrow, y), WHITE)
    full[self.at] = color
    full = full.reshape(height, width, 3)
    small = full.reshape(height // 2, 2, width // 2, 2, 3).mean((1, 3))
    planes = tuple(np.ascontiguousarray(p).astype(np.uint8).ravel() for p in (full[..., 0], small[..., 1], small[..., 2]))
    return Picture(frame, t, self.size, planes, (width, width // 2, width // 2))


class Car(dict):
  def __init__(self, t, speed=SPEED, edge=LANE / 2 + 7.5):
    x = np.array([192. * (n / 32) ** 2 for n in range(33)])

    def lines(places):
      return [SimpleNamespace(x=x, y=np.full(33, -y), z=np.full(33, HEIGHT)) for y in places]
    super().__init__(
      carState=SimpleNamespace(standstill=speed == 0, vEgo=abs(speed), gearShifter='reverse' if speed < 0 else 'drive',
                               leftBlinker=False, rightBlinker=False),
      liveCalibration=SimpleNamespace(rpyCalib=ANGLES, height=[HEIGHT]),
      cameraOdometry=SimpleNamespace(trans=[speed, 0., 0.], rot=[0., 0., 0.], timestampEof=round(t * 1e9)), liveTracks=SimpleNamespace(points=[]),
      modelV2=SimpleNamespace(laneLines=lines((1.5 * LANE, LANE / 2, -LANE / 2, -1.5 * LANE)), roadEdges=lines((edge, -1.5 * LANE - .5)),
                              laneLineProbs=[.3, .95, .95, .9], roadEdgeStds=[.3, .3], leadsV3=[], timestampEof=round(t * 1e9),
                              meta=SimpleNamespace(laneChangeState='off', laneChangeDirection='none'),
                              position=SimpleNamespace(x=x, y=np.zeros(33), z=np.zeros(33))))
    self.updated, self.valid, self.alive = (dict.fromkeys(self, True) for _ in range(3))
    self.generations = dict.fromkeys(self, round(t * 1e9))


def plain(value):
  """the pycapnp of a Jetson takes no numbers of numpy: a message with one ends the program"""
  if isinstance(value, dict):
    return all(map(plain, value.values()))
  return all(map(plain, value)) if isinstance(value, (list, tuple)) else type(value) in (int, float, str, bool)


def drive(road, finder, frames=130, edge=None):
  """What it says in 6.5 s, with the way at that time."""
  said = []
  for n in range(0, frames, 2):                              # the other pictures are not looked at, so do not draw them
    t = 100 + n * .05
    finder.car(Car(t, edge=LANE / 2 + (edge or (.6 if road.gutter else 7.5))))
    answer = finder.picture(road.picture(n, t, SPEED * n * .05))
    if answer is not None:
      assert plain(answer)
      said.append((SPEED * n * .05, answer))
  return said


@pytest.fixture(params=sorted(FOCAL), ids=str)
def driven(request, core):
  road = Road(request.param)
  return road, drive(road, hud_marks.Finder(core))


@pytest.mark.parametrize('yellow', [YELLOW, (195, 124, 139)], ids=['fresh', 'worn'])
def test_nobody_is_told_to_go_over_a_broken_yellow_line(core, yellow):
  """Beyond it are two lanes, as well to be seen as ours: they are for those who come towards us."""
  road = Road(min(FOCAL))
  road.overtake, road.yellow = True, yellow
  said = drive(road, hud_marks.Finder(core), edge=2.1 * LANE)
  for way, answer in said[len(said) // 3:]:
    line, = (line for line in answer['lines'] if line['place'] == 0)
    if yellow == YELLOW:
      assert line['color'] == 'yellow' and 'dashed' not in line['style'] and answer['laneIndex'] in (0, 1), way
    assert not line['seen'] or line['color'] == 'yellow', way           # such paint may be anything: then nobody goes by it


@pytest.mark.parametrize('why', ['yellow', 'blue', 'blue from afar', 'yellow on the map', 'yellow on the map just now', 'not seen',
                                 'color not seen', 'another line'])
def test_a_line_that_is_no_longer_as_it_is_told_is_not_told_to_be_seen(core, why):
  """It is shown as before until the other look has been there for a while, but nobody goes over it meanwhile."""
  road, finder = Road(min(FOCAL), crosswalk=900., arrow=900.), hud_marks.Finder(core)

  def right(answer):
    return next(line for line in answer['lines'] if line['place'] == 1)
  last = right(drive(road, finder)[-1][1])
  assert last['seen'] and (last['style'], last['color']) == ('dashed', 'white')
  marks = finder.marks
  if why == 'not seen':
    marks.lines[2].near -= 41.
  elif why == 'color not seen':                   # somebody hides it, or lamps light it
    marks.lines[2].read -= 41.
  elif why == 'yellow on the map':                # that is there also when the model is not sure of the line
    marks.road.found = [(float(marks.road.here[2]) + .1, .5, True)]
  elif why == 'yellow on the map just now':       # the map is begun anew, and nobody has looked at the color since
    marks.lines[2].gilt = marks.gone
  elif why == 'another line':                     # a lane has begun beside us
    marks.lines[2].blank = 2
  elif why == 'blue from afar':
    marks.road.sides.tint[7] = .08
  else:
    marks.lines[2].color[:] = (.4, 0.) if why == 'yellow' else (0., .4)
  tidy = marks.tidy
  tidy.road_lines(marks, np.arange(33.) * 3, [.9] * 4, [np.full(33, (1.5 - n) * LANE) for n in range(4)], [np.full(33, 8.), np.full(33, -6.)],
                  [.3, .3], marks.road, marks.time, 1.)
  now = right(tidy.tell(marks))
  assert not now['seen'] and (now['style'], now['color']) == ('dashed', 'white')


def test_nobody_goes_by_the_number_of_lanes_beside_a_line_that_may_be_yellow(core):
  finder = hud_marks.Finder(core)
  told = drive(Road(min(FOCAL), crosswalk=900., arrow=900.), finder)[-1][1]
  marks = finder.marks
  sides, line = marks.road.sides, marks.lines[2]
  assert told['laneCount'] == marks.message()['laneCount'] == sides.told[1] + 1 > 1
  line.color[0] = .31                             # while it stands, too
  assert marks.message()['laneCount'] == marks.message()['laneIndex'] == 0
  line.color[0], line.blank = 0., 1
  assert marks.message()['laneCount'] == 0
  line.blank, marks.tidy.gilt = 0, {1}            # the next one looks yellow
  assert marks.message()['laneCount'] == 0
  marks.tidy.gilt = {0}                           # on that side there are none
  assert marks.message()['laneCount'] == sides.told[1] + 1
  found, marks.road.found = marks.road.found, [(float(marks.road.here[2]), .5, True)]
  assert marks.message()['laneCount'] == 0
  marks.road.found = found
  sides.dim = True                                # the model does not see our lines
  assert marks.message()['laneCount'] == 0


def test_a_line_whose_paint_is_gone_is_soon_no_longer_told(core):
  """The road is seen as well as before, but there is nothing on it."""
  road = Road(min(FOCAL), crosswalk=900., arrow=900.)
  road.bare = 60.
  said = drive(road, hud_marks.Finder(core), frames=260)
  right = [(way, next((line for line in answer['lines'] if line['place'] == 1), None)) for way, answer in said]
  assert all(line['seen'] and line['style'] == 'dashed' for way, line in right if 30 < way < 45)
  assert not any(line and line['seen'] and line['style'] == 'dashed' for way, line in right if way > 60 + 45)


@pytest.mark.parametrize('pale', [(150, 127, 128), (150, 114, 134)])      # as it often is: some of the line's color is on it
def test_a_line_beside_a_pale_gutter_is_no_double_line(core, pale):
  road = Road(min(FOCAL), gutter=True)
  road.pale = pale
  last = drive(road, hud_marks.Finder(core))[-1][1]
  line, = (line for line in last['lines'] if line['place'] == 0)
  assert (line['style'], line['color'], line['alpha']) == ('solid', 'yellow', 1.)


def test_the_road_is_found_as_it_is(driven):
  road, said = driven
  assert len(said) >= 60                                   # ten a second
  way, last = said[-1]
  assert .88 * SPEED < last['speed'] < 1.03 * SPEED and last['valid'] and last['frameId'] == 128
  assert last['laneWidth'] == pytest.approx(LANE, abs=.15)
  assert max(map(abs, last['center'][3:21:2])) < .2        # 0 to 40 m ahead
  lines = {line['place']: line for line in last['lines'] if line['alpha'] > .5}
  assert (lines[0]['style'], lines[0]['color']) == ('doubleSolid', 'yellow')
  assert (lines[1]['style'], lines[1]['color']) == ('dashed', 'white')
  assert (lines[2]['style'], lines[2]['color'], lines[2]['edge']) == ('solid', 'white', True)
  assert (last['laneIndex'], last['laneCount']) == (1, 2)
  assert len(last['leftEdge']) == len(last['rightEdgeAlpha']) == len(last['center']) // 2 and min(last['rightEdgeAlpha']) > .9
  assert np.abs(np.array(last['rightEdge']) - 1.5 * LANE - .5).max() < .3


@pytest.mark.parametrize('apart, style', [(.15, 'doubleSolid'), (0., 'solid')])
def test_the_yellow_line_beyond_the_next_lane_is_yellow_and_as_many_as_it_is(core, apart, style):
  road = Road(min(FOCAL), crosswalk=900., arrow=900., pocket=(-200., -190.))
  road.double = apart
  lines = {line['place']: line for line in drive(road, hud_marks.Finder(core))[-1][1]['lines'] if line['alpha'] > .5}
  assert (lines[-1]['style'], lines[-1]['color']) == (style, 'yellow') and min(lines) == -1
  assert (lines[0]['style'], lines[0]['color']) == ('dashed', 'white')


@pytest.mark.parametrize('one, other', [(('solid', 0.), ('doubleSolid', .15)), (('doubleSolid', .15), ('solid', 0.))])
def test_where_one_yellow_line_becomes_two_or_two_one_it_is_told_soon_and_once(core, one, other):
  road = Road(min(FOCAL), crosswalk=900., arrow=900.)
  road.double, road.beyond = one[1], (50., other[1])
  said = [(way, line['style']) for way, answer in drive(road, hud_marks.Finder(core), 260) for line in answer['lines'] if line['place'] == 0 and way > 24]
  assert {style for way, style in said if way < 32} == {one[0]} and {style for way, style in said if way > 78} == {other[0]}
  assert sum(a[1] != b[1] for a, b in zip(said, said[1:], strict=False)) == 1


def looks(core, told, step, count=40, lines=(0,)):
  """twins() as if a look were so many metres after the one before; told: what pair() says of the line at that y"""
  from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, Line
  finder = hud_marks.Finder(core).marks
  finder.light, finder.tidy.middle = 90., np.zeros(len(ALONG))
  finder.tidy.lines = {k: Line(('solid', 'yellow')) for k in lines}
  for line in finder.tidy.lines.values():
    line.alpha = 1.
  finder.pair = lambda _x, way, *_: told(float(way[0]))
  for _ in range(count):
    finder.tidy.driven = step
    finder.twins(None, 0)
  return finder.tidy.lines


def test_creeping_a_line_is_looked_at_anew_every_half_metre(core):
  line = looks(core, lambda y: 1, .2)[0]
  assert line.twin > 3 and 12 <= line.pairs <= 16


def test_one_picture_counts_once_however_long_we_stand(core):
  line = looks(core, lambda y: 1, 0.)[0]
  assert line.pairs == 1 and line.twin < 3


def test_a_line_that_tells_nothing_does_not_keep_the_others_from_being_looked_at(core):
  lines = looks(core, lambda y: None if y > 0 else 1, 3., lines=(0, 1))
  assert lines[0].pairs == 0 and lines[1].twin > 3 and lines[1].pairs > 8


def test_a_road_that_no_line_was_sure_of_yet_can_be_forgotten(core):
  road = hud_marks.Finder(core).marks.road
  road.beyond()
  road.forget(1)
  assert road.count == 0 and road.sides.told == [None, None]


def test_while_we_stand_a_line_remains_what_it_was(core):
  """whatever falls on it: only where we have not looked before, it may be another one"""
  finder, road = hud_marks.Finder(core), Road(min(FOCAL), crosswalk=900., arrow=900.)
  road.double = .12
  way = drive(road, finder)[-1][0]
  road.yellow = WHITE

  def line(n, way, speed):
    finder.car(Car(100 + n * .05, speed=speed))
    said = finder.picture(road.picture(n, 100 + n * .05, way))
    return said and next((line['style'], line['color']) for line in said['lines'] if line['place'] == 0)
  assert {line(n, way, 0.) for n in range(130, 250, 6)} - {None} == {('doubleSolid', 'yellow')}
  assert [line(n, way + SPEED * (n - 250) * .05, SPEED) for n in range(250, 340, 4)][-1] == ('doubleSolid', 'white')


def test_what_is_painted_is_found_in_its_place(driven):
  road, said = driven
  found = {}
  for way, answer in said:
    for mark in answer['marks']:
      if mark['alpha'] > .9:
        xy = np.array(mark['xy']).reshape(-1, 2)
        found.setdefault(mark['kind'], []).append((way + xy[:, 0].min(), way + xy[:, 0].max(), xy[:, 1].min(), xy[:, 1].max(), way))
  assert set(found) == {'crosswalk', 'stopLine', 'arrow'}
  bars = np.array(found['crosswalk'])
  assert np.median(bars[:, :2]) == pytest.approx(road.crosswalk, abs=1.2)
  assert bars[0, 4] < road.crosswalk - 15                  # soon enough to be of use
  assert np.median(bars[:, 3] - bars[:, 2]) == pytest.approx(.45, abs=.05)
  line = np.array(found['stopLine'])
  assert np.all(line[:, 1] < road.crosswalk - 2) and np.all(line[:, 0] > road.crosswalk - 8)
  arrow = np.array(found['arrow'])
  assert np.median(arrow[:, :2]) == pytest.approx(road.arrow, abs=1.)
  assert abs(np.median(arrow[:, 2:4])) < .6


def test_a_lane_that_begins_beside_hatched_ground(core):
  hatched, pocket = (34., 64.), (66., 84.)
  finder = hud_marks.Finder(core)
  said = drive(Road(min(FOCAL), crosswalk=900., arrow=900., hatched=hatched, pocket=pocket), finder, 200)
  ground, bends = [], []
  for way, answer in said:
    ground += [np.array(mark['xy']).reshape(-1, 2) + (way, 0) for mark in answer['marks'] if mark['kind'] == 'hatch' and mark['alpha'] > .9]
    assert all(mark['color'] == 'yellow' for mark in answer['marks'] if mark['kind'] == 'hatch' and mark['alpha'] > .9)
    bends += [(way, line['place'], *line['bends']) for line in answer['lines'] if line.get('bends') and line['alpha'] > .9 and line['bends'][0] > -20]
  ground = np.concatenate(ground)
  assert hatched[0] - 5 < ground[:, 0].min() < hatched[0] + 9 and hatched[1] - 9 < ground[:, 0].max() < hatched[1] + 12
  assert -LANE / 2 - 3. < ground[:, 1].min() and ground[:, 1].max() < -LANE / 2 + .1      # to the left of the line
  bends = np.array(bends)
  assert bends[0, 0] < pocket[0] + 6 and (bends[:, 1] == -1).all()    # soon enough, and it is the line beyond the new lane
  assert np.median(bends[:, 0] + (bends[:, 2] + bends[:, 3]) / 2) == pytest.approx(np.mean(pocket), abs=5)
  assert np.median(bends[:, 4]) == pytest.approx(LANE, abs=.3) and np.median(bends[:, 5]) == pytest.approx(0, abs=.1)
  way, last = said[-1]
  assert finder.marks.road.sides.told == [1, 1]
  lines = {line['place']: line for line in last['lines'] if line['alpha'] > .5}
  assert (lines[0]['style'], lines[0]['color']) == ('dashed', 'white') and lines[-1]['color'] == 'yellow'


@pytest.mark.parametrize('places, steps', [
  (.9 * np.arange(8), 8), (.9 * np.array([0, 1, 2, 4, 5, 6, 7]), 7), (1.2 * np.arange(5), 5),
  ([0., 3.4, 6.8, 10.2], 1), ([0., 3.4, 4.1, 7.6, 10.2], 2), ([0., 1., 2.45, 5.2, 7.7], 3)])
def test_only_bars_at_even_steps_make_a_crosswalk(places, steps):
  """the ends of dashed lines beside each other do not, nor posts"""
  found, there = marks.in_step(np.array(places))
  assert found == steps if steps > 4 else found <= max(steps, 3) or there < .7


def test_it_looks_less_while_the_car_stands(core):
  finder, looks = hud_marks.Finder(core), []
  finder._look = lambda picture: looks.append(picture.frame_id)
  finder.marks.message = dict
  for speed, first in ((12., 0), (0., 100)):
    for n in range(first, first + 100):
      finder.car(Car(100 + n * .05, speed))
      finder.picture(SimpleNamespace(frame_id=n, t=100 + n * .05))
  assert 18 <= len([n for n in looks if n < 100]) <= 21 and 9 <= len([n for n in looks if n >= 100]) <= 11


def test_nothing_is_said_of_what_is_not_known(core):
  finder = hud_marks.Finder(core)
  picture = SimpleNamespace(frame_id=1, t=100.)
  assert finder.known is None and finder.picture(picture) is None
  finder.car(Car(98.))                                      # the car's data stopped 2 s ago
  assert finder.picture(picture) is None
  finder.car(Car(100.))
  finder._look = lambda picture: None
  assert finder.picture(picture) is None                    # nothing has been looked at yet
  assert math.isclose(finder.known, 100.)


class Bare(Road):
  """Nothing is painted on it."""
  def picture(self, frame, t, way):
    width, height = self.size
    color = np.full(width * height // 4, 128, np.uint8)
    return Picture(frame, t, self.size, (np.full(width * height, 92, np.uint8), color, color), (width, width // 2, width // 2))


@pytest.mark.parametrize('probs, places', [([0., .95, 0., 0.], {0}), ([0., .95, .95, 0.], {0, 1}), ([0., .3, 0., 0.], set())])
def test_a_line_that_nobody_sees_is_not_drawn(core, probs, places):
  finder, answer = hud_marks.Finder(core), None
  road = Bare(min(FOCAL))
  for n in range(0, 40, 2):
    car = Car(100 + n * .05)
    car['modelV2'].laneLineProbs = probs
    finder.car(car)
    answer = finder.picture(road.picture(n, 100 + n * .05, 0.)) or answer
  assert {line['place'] for line in answer['lines'] if line['alpha'] > 0} == places and bool(answer['center']) == bool(places)


@pytest.mark.parametrize('moved', [.5, 0.])
def test_a_line_stays_for_a_moment_without_a_sign_of_it(moved):
  from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, KEEP, Tidy
  tidy, x = Tidy(), np.linspace(0, 100, 33)
  lines = [np.full(33, v) for v in (5.1, 1.7, -1.7, -5.1)]
  road = SimpleNamespace(sides=Sides(), count=0, index=0, found=())
  this = SimpleNamespace(lines=[None] * 4, lane=lambda line: None, pose=np.zeros(3), road=road, time=0., plan=None, signal=0,
                         ahead=lambda p: np.asarray(p, float), doubted=lambda k: False, turning=lambda k: False,
                         posts=SimpleNamespace(posts=[]))
  shown = []
  for n in range(400):
    this.time = n * .1
    probs = [0., .9, .9 if n < 50 else 0., 0.] if n < 230 else [0., 0., 0., 0.]
    tidy.follow(this, x, lines, probs, [np.full(33, 9.), np.full(33, -9.)], [2., 2.], moved)
    told = tidy.tell(this)
    shown.append({line['place'] for line in told['lines'] if line['alpha'] > .5})
    assert bool(told['center']) or not told['lines']
  if not moved:                                             # what was seen is still there: a car that waits at a crosswalk
    assert shown[40] == {0, 1} == shown[-1]
    return
  gone = 50 + int(max(KEEP[0] * 10, KEEP[1] / moved))
  assert shown[40] == {0, 1} == shown[gone - 2] and shown[gone + 10] == {0}
  assert not told['center'] and not told['lines'] and len(ALONG) * 2 > 40      # nothing to go by: the screens draw the model's lines


def test_what_is_no_number_goes_no_further(core):
  finder = hud_marks.Finder(core)
  finder.car(Car(100.))
  good = finder.model
  odd = [('cameraOdometry', {'trans': [math.inf, 0., 0.]}), ('cameraOdometry', {'rot': [0., 0., math.nan]}),
         ('liveCalibration', {'rpyCalib': (math.nan, 0., 0.)}), ('modelV2', {'laneLineProbs': [math.nan] * 4}), ('modelV2', {'laneLineProbs': [.5] * 3})]
  for name, values in odd:
    car = Car(100.05)
    car[name].__dict__.update(values)
    car.updated = {key: key == name for key in car}
    finder.car(car)
    assert finder.heard == 100. and finder.angles == ANGLES and finder.model is good
  car = Car(100.1)
  lead = [SimpleNamespace(prob=.9, x=x, y=y) for x, y in (([14.], []), ([9.], [math.nan]), ([20.], [1.]))]
  car['modelV2'].leadsV3 = lead
  car['liveTracks'] = SimpleNamespace(points=[SimpleNamespace(dRel=9., yRel=math.nan, vRel=9.)])
  finder.car(car)
  assert finder.model[-1] == [(20., -1.)] and finder.others == [] and math.isclose(finder.heard, 100.1)
  car['modelV2'].laneLines[2].y = car['modelV2'].laneLines[2].y[:20]
  before = finder.model
  finder.car(car)
  assert finder.model is before


def test_the_way_of_the_model_and_the_blinker_go_along(core):
  """y to the left; what is no way does not keep the lines from being used, and an old word of the car tells of no blinker"""
  finder, seen = hud_marks.Finder(core), []
  road, x = Road(min(FOCAL)), np.linspace(0., 40., 33)
  for n, y in enumerate((x / 10, x * math.nan, x[:20], x / 10)):
    car = Car(100 + n * .1)
    car['modelV2'].position, car['carState'].rightBlinker = SimpleNamespace(x=x, y=y), True
    if n == 3:
      finder.stood -= 9.
      car.updated['carState'] = False
    finder.car(car)
    assert math.isclose(finder.modelled, 100 + n * .1)
    seen.append((finder.model[-2], finder.signal))
    if n == 0:
      assert finder.picture(road.picture(0, 100., 0.)) is not None
      assert finder.marks.signal == -1 and np.allclose(finder.marks.ahead(finder.marks.plan[1])[-1], (40., -4.))
  assert [signal for _, signal in seen] == [-1, -1, -1, 0]
  assert [way is None for way, _ in seen] == [False, True, True, False]


def test_that_the_car_goes_straight_on_after_all_is_known_with_the_next_answer(core):
  """not only when the next picture is looked at"""
  finder, road = hud_marks.Finder(core), Road(min(FOCAL))
  for n, way in enumerate((np.linspace(0., 40., 33), [])):
    car = Car(100 + n * .1)
    car['modelV2'].position, car['carState'].leftBlinker = SimpleNamespace(x=way, y=way), n == 0
    finder.car(car)
    assert finder.picture(road.picture(2 * n, 100 + n * .1, 0.)) is not None
    assert (finder.marks.plan is None, finder.marks.signal) == ((False, 1), (True, 0))[n]
  assert finder.since == 2                                  # it was not


def test_nothing_of_a_turn_is_left_when_the_clock_was_set_back(core):
  this = marks.RoadMarks(core)
  roads = this.tidy.crossroads
  roads.off, roads.since, roads.surely, roads.way = -1, 1.9, True, (np.zeros((9, 2)), np.zeros(9))
  this.reset()
  assert (roads.all, roads.off, roads.since, roads.surely, roads.way, this.plan) == ([], 0, 0., False, None, None)


def test_a_model_cut_off_or_out_of_this_world_is_not_used(core):
  finder = hud_marks.Finder(core)
  finder.car(Car(100.))
  good = finder.model
  for change in ('short', 'back', 'far', 'near', 'end', 'hole'):
    car = Car(100.05)
    for line in (*car['modelV2'].laneLines, *car['modelV2'].roadEdges):
      if change == 'short':
        line.x, line.y = line.x[:1], line.y[:1]
      elif change == 'back':
        line.x = line.x[::-1]
      elif change == 'far':
        line.y = line.y + 1e20
      elif change == 'end':                                   # nothing near the car
        line.x, line.y = line.x[-10:], line.y[-10:]
      elif change == 'hole':
        line.x, line.y = np.delete(line.x, range(3, 20)), np.delete(line.y, range(3, 20))
      else:
        line.x = line.x / 10
    finder.car(car)
    assert finder.model is good and finder.modelled == 100., change
  car = Car(100.1)
  car['modelV2'].leadsV3 = [SimpleNamespace(prob=.9, x=[9.], y=[1e20])]
  car['liveTracks'] = SimpleNamespace(points=[SimpleNamespace(dRel=9., yRel=1e20, vRel=9.)])
  finder.car(car)
  assert finder.model[-1] == [] == finder.others and finder.modelled == pytest.approx(100.1)


def test_what_the_comma_calls_invalid_is_not_used(core):
  finder = hud_marks.Finder(core)
  car = Car(100., speed=0.)
  car.valid = dict.fromkeys(car, False)
  finder.car(car)
  assert finder.heard is finder.modelled is None and not finder.standing


def test_the_last_word_of_a_car_that_stood_expires(core, monkeypatch):
  finder, now = hud_marks.Finder(core), SimpleNamespace(t=50.)
  monkeypatch.setattr(hud_marks, 'time', SimpleNamespace(monotonic=lambda: now.t))
  car = Car(100., speed=0.)
  car['liveTracks'] = SimpleNamespace(points=[SimpleNamespace(dRel=9., yRel=1., vRel=9.)])
  finder.car(car)
  assert finder.standing and finder.others
  car.updated = {key: key == 'cameraOdometry' for key in car}
  now.t += 1.
  finder.car(car)
  assert not finder.standing and finder.others == []


def test_a_car_that_goes_back_goes_back(core):
  finder = hud_marks.Finder(core)
  finder._look = lambda picture: setattr(finder.marks, 'placed', True)
  for n in range(41):
    finder.car(Car(100 + n * .05, -2.))
    finder.picture(SimpleNamespace(frame_id=n, t=100 + n * .05))
  assert finder.marks.pose[0] == pytest.approx(-4 * finder.marks.scale, abs=.11) and finder.marks.message()['speed'] == pytest.approx(-2 * finder.marks.scale)


def test_a_clock_that_is_set_back_stops_nothing(core):
  finder, said = hud_marks.Finder(core), []
  finder._look = lambda picture: setattr(finder.marks, 'placed', True)
  finder.marks.message = dict
  for n in range(40):
    t = 100 + n * .05 - .7 * (n > 20)
    finder.car(Car(t))
    if finder.picture(SimpleNamespace(frame_id=n, t=t)):
      said.append(n)
  assert max(np.diff(said)) <= 3 and finder.marks.time == pytest.approx(100 + 39 * .05 - .7)


def test_one_late_picture_is_left_out(core):
  finder, said, looked = hud_marks.Finder(core), [], []
  finder._look = lambda picture: (looked.append(picture.frame_id), setattr(finder.marks, 'placed', True))
  finder.marks.message = dict
  for n in range(30):
    finder.car(Car(100 + n * .05, 0.))
    if finder.picture(SimpleNamespace(frame_id=n, t=100 + n * .05 - .1 * (n == 11))):
      said.append(n)
  assert max(np.diff(said)) <= 3 and max(np.diff(looked)) <= 11 and finder.marks.time == pytest.approx(100 + 29 * .05)


def test_the_car_goes_as_evenly_as_its_wheels(core):
  """The camera's odometry is off by 1 m/s now and then, and its metre is another one."""
  rng, pace, shown = np.random.default_rng(1), Pace(), []
  for n in range(1200):
    real = 15 + 3 * math.sin(n / 100)
    shown.append((pace(.95 * real + np.interp(n, range(0, 1201, 20), rng.normal(0, .7, 61)) if n % 1200 else 0., real), .95 * real))
  a, b = np.array(shown[400:]).T
  assert np.abs(a - b).max() < .25 and np.abs(np.diff(a - b)).max() < .01
  assert pace(12., None) == 12. and pace(12., math.nan) == 12.
  assert pace(12., 40.) == pytest.approx(12 + .8 + .12 * 12)               # they slip
  assert pace(-2., -2.) == pytest.approx(-2 * pace.metre)


def test_wheels_that_slip_do_not_change_their_metre(core):
  pace = Pace()
  for _ in range(20):
    pace(20., 26.)
  assert pace.metre == 1. and pace(20., 20.) == 20.


def test_a_car_that_rolls_back_in_drive_goes_back(core):
  finder = hud_marks.Finder(core)
  for n in range(60):
    car = Car(100 + n * .05, -.5)
    if n >= 20:
      car['carState'].gearShifter = 'drive'
      car['carState'].vEgo = -.5 if n < 40 else .5                        # some cars tell which way, some do not
    finder.car(car)
    if not 40 <= n < 50:
      assert finder.way[-1][1] == pytest.approx(-.5, abs=.1), n


def test_the_lever_is_right_again_after_the_car_has_stood(core):
  """It rolls on in R, stands, and goes back then."""
  finder = hud_marks.Finder(core)
  for n in range(60):
    car = Car(100 + n * .05, .5 if n < 30 else 0. if n < 50 else -.5)
    car['carState'].gearShifter = 'reverse'
    finder.car(car)
    if not n < 10:
      assert finder.way[-1][1] == pytest.approx(car['cameraOdometry'].trans[0], abs=.1), n


def test_a_picture_told_again_by_the_model_is_the_same_look(core):
  finder = hud_marks.Finder(core)
  finder.car(Car(100.))
  once, car = finder.model, Car(100.05)
  car['modelV2'].timestampEof = Car(100.)['modelV2'].timestampEof
  finder.car(car)
  assert finder.model is once
  finder.car(Car(100.1))
  newer = finder.model
  assert newer is not once
  car['modelV2'].timestampEof -= 50_000_000       # and one from before it, out of turn
  finder.car(car)
  assert finder.model is newer
  finder.car(Car(50.))                            # the clock was set back
  assert finder.model is not newer


@pytest.mark.parametrize('broken', ['valid', 'nan', 'rare'])
def test_what_the_wheels_said_long_ago_does_not_count(core, broken):
  finder, shown = hud_marks.Finder(core), []
  for n in range(80):
    speed = 20. if n < 40 else 20 - (n - 40) * .3
    car = Car(100 + n * .05, speed)
    if n >= 40:
      car.valid['carState'] = broken != 'valid' and (broken != 'rare' or n % 20 == 0)
      car['carState'].vEgo = math.nan if broken == 'nan' else 20.          # and what comes is wrong
    finder.car(car)
    shown.append(finder.way[-1][1] - speed)
  late = [n for n in range(40, 80) if broken != 'rare' or n % 20 > 3]
  assert np.abs(np.array(shown)[late]).max() < 1e-6 and finder.pace.metre == 1.


def test_after_a_gap_in_time_nothing_of_before_is_told(core):
  marks = hud_marks.Finder(core).marks
  marks.calm.gaps, marks.calm.time = [[10., 20., 1.]], 100.
  marks.move(100., 8., 0.)
  marks.move(100.51, 8., 0.)
  assert marks.calm.gaps == [] and marks.calm.time is None


def test_a_model_far_off_the_road_is_not_taken(core):
  finder = hud_marks.Finder(core)
  finder.car(Car(100.))
  good, car = finder.model, Car(100.05)
  for line in car['modelV2'].laneLines:
    line.y = [y + 500. for y in line.y]
  finder.car(car)
  assert finder.model is good and finder.modelled == 100.


def test_an_answer_that_took_too_long_is_none(core):
  finder = hud_marks.Finder(core)
  finder.car(Car(100.))
  picture = SimpleNamespace(t=100.1)
  assert finder.fresh(picture, 100.4) and not finder.fresh(picture, 100.55) and not finder.fresh(picture, 99.4)


@pytest.mark.parametrize('told', [
  None, {}, {'t': 100.}, {'t': 'x', 'at': []}, {'t': 100., 'at': 3}, {'t': 100., 'at': [[50.]]}, {'t': 100., 'at': [[50., [[1.5, 'x', 1]], 0.]]},
  {'t': 100., 'at': [[50., [[1.5, 1e9, 1]], 0.]]}, {'t': 100., 'at': [[50., [[1.5, 9., 99]], 0.]]}, {'t': 90., 'at': [[50., [[1.5, 9., 2]], 0.]]}])
def test_junctions_that_make_no_sense_are_not_taken(core, told):
  finder, heard = hud_marks.Finder(core), []
  finder.marks.time, finder.marks.speed = 100.2, 10.
  finder.marks.tidy.crossroads.hear = lambda all_, *_: heard.extend(all_)
  finder.junctions(told)
  assert heard == []
  finder.junctions({'t': 100.1, 'at': [[50., [[1.5, 9., 2]], None]]})
  assert heard == [(pytest.approx(49.), [(1.5, 9., 2)], None)]


def test_rows_shorter_than_the_picture_are_refused(core):
  finder = hud_marks.Finder(core)
  finder.car(Car(100.))
  picture = Bare(min(FOCAL)).picture(0, 100., 0.)
  for strides in ((picture.strides[0], 1, 1), (100, 50, 50)):
    with pytest.raises(ValueError, match='Strides'):
      finder._look(replace(picture, strides=strides))


@pytest.mark.parametrize('silent', ['cameraOdometry', 'modelV2'])
def test_pictures_alone_are_not_enough(core, silent):
  finder, said = hud_marks.Finder(core), []
  finder._look = lambda picture: setattr(finder.marks, 'placed', True)
  finder.marks.message = dict
  for n in range(60):
    car = Car(100 + n * .05)
    if n > 20:
      car.updated[silent] = False
    finder.car(car)
    if finder.picture(SimpleNamespace(frame_id=n, t=100 + n * .05)):
      said.append(n)
  assert 20 < max(said) <= 30


def test_the_picture_is_laid_out_anew_when_its_measures_change(core):
  finder, road, placed = hud_marks.Finder(core), Bare(min(FOCAL)), []
  finder.marks.see = lambda *_: None
  finder.car(Car(100.))
  picture = road.picture(0, 100., 0.)
  finder._look(picture)
  placed.append(finder.marks.placed)
  finder.height = HEIGHT + .3                               # the angles are the same
  finder._look(picture)
  placed.append(finder.marks.placed)
  width, height = road.size
  wide = np.full((width // 2 + 32) * (height // 2), 128, np.uint8)
  finder._look(replace(picture, planes=(picture.planes[0], wide, wide), strides=(width, width // 2 + 32, width // 2 + 32)))
  placed.append(finder.marks.placed)
  assert len(set(placed)) == 3 and finder.marks.uv_stride == width + 64


class Straight:
  """a straight road for tidy.Tidy, without pictures; looks: what the picture says of the model's four lines"""
  def __init__(self):
    from openpilot.selfdrive.carrot.road_marks.tidy import Tidy
    self.tidy, self.x, self.time, self.pose, self.light, self.things = Tidy(), np.linspace(0, 100, 33), 0., np.zeros(3), 100., []
    self.road, self.posts, self.plan, self.signal = SimpleNamespace(sides=Sides(), count=0, index=0, found=()), SimpleNamespace(posts=[]), None, 0

  def ahead(self, p):
    return np.asarray(p, float) - self.pose[:2]

  def lane(self, line):
    return line

  def sure(self, line, style):
    return True

  def turning(self, k):
    return False

  def doubted(self, k):
    return False

  def go(self, seconds, probs, looks, moved=0., edge=9., doubt=2.):
    told = None
    self.lines = looks
    for n in range(round(seconds * 10)):
      self.time += .1
      self.pose = self.pose + (moved / 5, 0., 0.)
      if n % 5 == 0:
        self.tidy.follow(self, self.x, [np.full(33, v) for v in (5.1, 1.7, -1.7, -5.1)], probs, [np.full(33, edge), np.full(33, -edge)], [doubt] * 2, moved)
      told = self.tidy.tell(self)
    return told


def drawn(told):
  """what is drawn of the lines, seen a moment ago or not"""
  return [{k: v for k, v in line.items() if k != 'seen'} for line in told['lines']]


LOOKS = [('solid', 'yellow'), ('dashed', 'white'), ('dashed', 'white'), ('solid', 'white')]


def test_standing_all_lines_stay_as_they_were_seen(core):
  road = Straight()
  before = road.go(4., [.9] * 4, LOOKS)
  assert [(line['place'], line['style'], line['color'], line['seen']) for line in before['lines']] == [(k - 1, *look, True) for k, look in enumerate(LOOKS)]
  after = road.go(20., [0.] * 4, [None] * 4)
  assert drawn(after) == drawn(before) and not any(line['seen'] for line in after['lines'])


def test_dashes_nobody_is_sure_of_are_drawn_all_the_same(core):
  road, doubtful = Straight(), Straight()
  doubtful.sure = lambda line, style: style == 'solid'
  told, other = road.go(4., [.9] * 4, LOOKS), doubtful.go(4., [.9] * 4, LOOKS)
  assert drawn(told) == drawn(other) and [line['seen'] for line in other['lines']] == [True, False, False, True]


def test_standing_an_edge_that_was_seen_is_not_guessed_anew(core):
  road = Straight()
  road.road = SimpleNamespace(sides=alone(), count=1, index=1, found=())
  before = road.go(6., [.9] * 4, LOOKS, edge=3.8, doubt=.3)
  after = road.go(20., [.9] * 4, LOOKS, edge=3.8, doubt=2.)
  assert before['leftEdge'][4] == pytest.approx(3.8, abs=.1) == pytest.approx(after['leftEdge'][4], abs=.1)


def test_a_crosswalk_in_sight_stays_when_the_lines_end_before_it(core):
  from openpilot.selfdrive.carrot.road_marks.tidy import Row
  road = Straight()
  road.go(2., [.9] * 4, LOOKS)
  at = np.array([road.pose[0] + 23.5, 0.])
  road.tidy.rows = [Row(1, at, kind='crosswalk', length=4., skew=0., tilted=False, color='white', left=0, right=1, bad=0, good=9)]
  road.go(4., [0.] * 4, [None] * 4, moved=2.1)              # 17 m
  told = road.go(3., [0.] * 4, [None] * 4)
  assert told['center'] and [mark for mark in told['marks'] if mark['kind'] == 'crosswalk' and mark['alpha'] == 1.]
  assert not Straight().go(1., [0.] * 4, [None] * 4)['center']


def test_a_crosswalk_is_never_shown_twice(core):
  """From far away it was placed 5 m too far; while its first bars are still known, the same one is found where it is."""
  road = Straight()
  road.world, road.stops = lambda x, y: np.array([x, y]) + road.pose[:2], list
  road.go(2., [.9] * 4, LOOKS)

  def walk(x, bars=6):
    return dict(head=0., length=4., sure=True, even=True, bars=[(n, np.array([x, 2.2 - .9 * n]), 4., .45, 'white') for n in range(bars)])

  def shown(walks):
    road.tidy.across(road, walks)
    marks = [v for v in road.go(.2, [.9] * 4, LOOKS)['marks'] if v['kind'] == 'crosswalk']
    return sorted({round(sum(v['xy'][::2]) / 4) for v in marks if v['alpha'] > .5}), len(marks)

  for _ in range(8):
    places, bars = shown([walk(14.)])
  assert places == [14]
  assert shown([walk(14., 9), walk(8.5, 3)])[0] == [14]           # a bit of one
  seen = [shown([walk(14.), walk(8.5)])[0] for _ in range(12)]
  assert max(map(len, seen)) == 1 and seen[-1] == [8] and seen[0] == [14]
  assert shown([walk(8.5), walk(8.5 + 14)])[0] == [8] and [shown([walk(8.5), walk(8.5 + 14)])[0] for _ in range(5)][-1] == [8, 22]     # two of them


@pytest.mark.parametrize('bars, shift', [(6, 1), (8, 0)])
def test_a_slanted_crosswalk_that_is_not_seen_while_the_car_stands_stays(core, bars, shift):
  """It is seen up to the other side, or counted from another lane, and then no more: some of it lies nearer than where one must be seen."""
  road = Straight()
  road.world, road.stops = lambda x, y: np.array([x, y]) + road.pose[:2], list
  road.go(2., [.9] * 4, LOOKS)
  walks = [dict(head=0., length=4., sure=True, even=True,
                bars=[(n, np.array([9 + .6 * (.9 * n - 1.35), .9 * n - 1.35]), 4., .45, 'white') for n in range(bars)])]
  for _ in range(4):
    road.tidy.across(road, walks)
  row, = road.tidy.rows
  assert row.tilted
  if shift:
    road.tidy.middle = road.tidy.middle + road.tidy.width
    road.tidy.recount(road, 1)
    road.tidy.across(road, walks)
  for _ in range(9):
    road.tidy.across(road, [])
  assert road.tidy.rows == [row] and not row.lost


def test_an_arrow_and_a_crosswalk_have_different_names(core):
  from openpilot.selfdrive.carrot.road_marks.tidy import Row, Tidy
  tidy = Tidy()
  tidy.middle, tidy.on, tidy.want, tidy.pose = np.zeros(23), 1., {0, 1}, np.zeros(3)
  tidy.rows = [Row(1, np.array([32., 0.]), kind='crosswalk', length=4., skew=0., tilted=False, color='white', left=0, right=1, bad=0, good=9)]
  tidy.arrows = [Row(1, np.array([14., 0.]), kind='arrow', thing=1, lane=0, votes={}, shape='straight')]
  tidy.rows[0].alpha = tidy.arrows[0].alpha = 1.
  names = [mark['id'] for mark in tidy.tell(SimpleNamespace(pose=np.zeros(3), time=1., plan=None, signal=0, ahead=lambda p: np.asarray(p, float)))['marks']]
  assert len(names) > 3 and len(set(names)) == len(names)


@pytest.mark.parametrize('row', [True, False])
def test_a_crosswalk_does_not_go_with_the_lines(row):
  """Nobody sees a line any more where the crosswalk begins."""
  from openpilot.selfdrive.carrot.road_marks.tidy import Row, Tidy
  tidy, x = Tidy(), np.linspace(0, 100, 33)
  this = SimpleNamespace(lines=[None] * 4, lane=lambda line: None, pose=np.zeros(3), road=SimpleNamespace(sides=Sides(), count=0, index=0, found=()), time=0.,
                         ahead=lambda p: np.asarray(p, float), posts=SimpleNamespace(posts=[]), plan=None, signal=0,
                          doubted=lambda k: False, turning=lambda k: False)
  for n in range(300):
    this.time = n * .1
    lines, edges = ([np.full(33, v) for v in side] for side in ((5.1, 1.7, -1.7, -5.1), (9., -9.)))
    tidy.follow(this, x, lines, [0., .9, .9, 0.] if n < 50 else [0.] * 4, edges, [2., 2.], .5)
    if row:
      tidy.blind = 0.
      if not tidy.rows:
        tidy.rows = [Row(1, np.array([8., 0.]), kind='crosswalk', length=4., skew=0., tilted=False, color='white', left=0, right=1, bad=0, good=9)]
    told = tidy.tell(this)
  assert not [line for line in told['lines'] if line['alpha'] > 0] and bool(told['center']) == row == bool(told['marks'])


def test_outer_lines_go_once_nobody_has_seen_them_for_a_while(core):
  """Being kept is no sign of a line."""
  road = Straight()
  assert [line['place'] for line in road.go(2., [.9] * 4, LOOKS)['lines']] == [-1, 0, 1, 2]
  inner = [None, *LOOKS[1:3], None]
  assert len(road.go(4., [0., .9, .9, 0.], inner, moved=2.1)['lines']) == 4                  # 17 m
  assert [line['place'] for line in road.go(30., [0., .9, .9, 0.], inner, moved=2.1)['lines'] if line['alpha']] == [0, 1]


def test_standing_a_line_keeps_its_colour_when_only_that_is_no_longer_seen(core):
  road = Straight()
  before = road.go(4., [.9] * 4, LOOKS)
  assert drawn(road.go(10., [.9] * 4, [None] * 4)) == drawn(before)


def test_a_crosswalk_that_is_still_seen_stays_however_long_the_lines_are_gone(core):
  road = Straight()
  road.world, road.stops = lambda x, y: np.array([x, y]) + road.pose[:2], list
  road.go(2., [.9] * 4, LOOKS)
  at = road.pose[0] + 34.
  for n in range(40):                                         # 27 m, then the car stands before it
    road.tidy.across(road, [dict(head=0., length=4., sure=True, even=True, bars=[(k, np.array([at, 2.7 - .9 * k]), 4., .45, 'white') for k in range(7)])])
    told = road.go(.5, [0.] * 4, [None] * 4, moved=2.1 if n < 13 else 0.)
  assert told['center'] and [mark for mark in told['marks'] if mark['kind'] == 'crosswalk' and mark['alpha'] == 1.]


def test_an_edge_that_was_measured_a_little_is_not_guessed_anew(core):
  road = Straight()
  road.road = SimpleNamespace(sides=alone(), count=1, index=1, found=())
  before = road.go(1., [.9] * 4, LOOKS, edge=3.8, doubt=.7)
  after = road.go(20., [.9] * 4, LOOKS, edge=3.8, doubt=2.)
  assert before['leftEdge'][4] == pytest.approx(3.8, abs=.1) and after['leftEdge'][4] == pytest.approx(3.8, abs=.2)      # not 2.15


@pytest.mark.parametrize('name, values', [('cameraOdometry', {'trans': [1e20, 0., 0.]}), ('cameraOdometry', {'rot': [0., 0., 1e9]})])
def test_a_speed_of_no_car_is_not_driven(core, name, values):
  finder = hud_marks.Finder(core)
  car = Car(100.)
  car[name].__dict__.update(values)
  finder.car(car)
  assert finder.heard is None and not finder.way


@pytest.mark.parametrize('kind', ['valid', 'alive'])
def test_an_invalid_calibration_and_a_dead_standstill_are_not_used(core, kind):
  finder = hud_marks.Finder(core)
  car = Car(100., speed=0.)
  car['liveCalibration'] = SimpleNamespace(rpyCalib=(.2, .3, .4), height=[1.9])
  setattr(car, kind, dict.fromkeys(car, False))
  finder.car(car)
  assert not finder.standing and finder.modelled is None and (kind == 'alive' or finder.angles is None)


def test_the_change_of_lanes_is_the_models(core):
  finder, said = hud_marks.Finder(core), []
  told = [('off', 'none'), ('preLaneChange', 'left'), ('laneChangeStarting', 'left'), ('laneChangeFinishing', 'right'), ('off', 'none')]
  for n, (state, side) in enumerate(told):
    car = Car(100. + n * .05)
    car['modelV2'].meta = SimpleNamespace(laneChangeState=state, laneChangeDirection=side)
    finder.car(car)
    said.append(finder.changes)
  assert said == [0, 0, 1, -1, 0]


BARE = [('solid', 'white'), ('solid', 'white'), ('solid', 'yellow'), None]


@pytest.mark.parametrize('style, paint, right', [('solid', (-3.1,), -2.8), ('solid', (-1.7, -3.1), -1.7), ('dashed', (-3.1,), -1.7), ('solid', (), -1.7)])
def test_a_line_is_where_it_is_painted(core, style, paint, right):
  """On a wide worn road the model has a lane of the usual width: with nothing painted at its line, but farther out. A broken one may have
  a gap there, and where nothing is painted at all it knows best."""
  road = Straight()
  road.road.found = [(1.7, .3, False), *((d, .25, True) for d in paint)]
  told = road.go(12., [.1, .8, .8, 0.], [None, ('dashed', 'white'), (style, 'white'), None], moved=2.)
  assert -told['center'][9] - told['laneWidth'] / 2 == pytest.approx(right, abs=.25)


@pytest.mark.parametrize('edge, doubt, right', [(2.4, .3, -1.7), (2.4, 2., -2.8), (6., .3, -2.8)])
def test_the_curb_is_no_line(core, edge, doubt, right):
  """White as it is, it is beyond the edge of the road, where that is known"""
  road = Straight()
  road.road.found = [(1.7, .3, False), (-3.1, .25, True)]
  told = road.go(12., [.1, .8, .8, 0.], [None, ('dashed', 'white'), ('solid', 'white'), None], moved=2., edge=edge, doubt=doubt)
  assert -told['center'][9] - told['laneWidth'] / 2 == pytest.approx(right, abs=.25)


@pytest.mark.parametrize('edge, style', [(2.6, 'solid'), (6., 'dashed')])
def test_nobody_goes_over_a_line_beside_the_curb(core, edge, style):
  """Also when it is not known how many lanes there are: the pieces of a worn line look like dashes."""
  told = Straight().go(6., [.1, .9, .9, .1], [None, ('dashed', 'white'), ('dashed', 'white'), None], moved=2., edge=edge, doubt=.3)
  assert {line['place']: line['style'] for line in told['lines']} == {0: style, 1: style}


@pytest.mark.parametrize('edge, color', [(.6, 'white'), (3.7, 'blue')])
def test_snow_along_the_curb_is_no_blue_line(core, edge, color):
  """In the shade it is as blue as the paint of a bus lane is. That is never right beside the curb"""
  road = Road(min(FOCAL), crosswalk=900., arrow=900.)
  road.yellow, road.double = (150, 160, 96), 0.
  last = drive(road, hud_marks.Finder(core), edge=edge)[-1][1]
  assert {line['color'] for line in last['lines'] if line['place'] == 0 and line['alpha'] > .5} == {color}


class Lit(Road):
  """from `since` to `until` (m) a tunnel's yellow lamps are over the road, as bright as the day: what is brighter is more yellow by far"""
  def __init__(self, since, until):
    super().__init__(min(FOCAL), crosswalk=900., arrow=900.)
    self.since, self.until = since, until

  def picture(self, frame, t, way):
    shown = super().picture(frame, t, way)
    if not self.since < way < self.until:
      return shown
    width, height = self.size
    light = np.maximum(shown.planes[0].reshape(height, width)[::2, ::2].astype(np.float32).ravel() - 60, 0)
    u, v = (np.clip(p + k * light, 0, 255).astype(np.uint8) for p, k in zip(shown.planes[1:], (-.35, .07), strict=True))
    return replace(shown, planes=(shown.planes[0], u, v))


def test_white_lines_under_yellow_lamps_are_white(core):
  colors = [{line['place']: line['color'] for line in answer['lines'] if line['alpha'] > .5} for _, answer in drive(Lit(20., 900.), hud_marks.Finder(core))]
  assert all(said.get(1, 'white') == 'white' and said.get(2, 'white') == 'white' for said in colors) and len(colors[-1]) >= 3


def test_after_a_turn_the_lines_of_the_road_before_are_forgotten(core):
  finder = hud_marks.Finder(core)
  drive(Road(min(FOCAL), crosswalk=900., arrow=900.), finder, 80)
  marks = finder.marks
  assert all(line.color[0] > .5 or line.close for line in marks.lines[1:3])
  own = [line.close for line in marks.lines[1:3]]
  marks.beyond()
  assert [line.close for line in marks.lines[1:3]] == own and not marks.lines[0].close and not marks.lines[3].close
  marks.beyond(True)
  assert not any(line.close or line.age or line.color.any() for line in marks.lines)


def post(x, y, red=.6, **more):
  return SimpleNamespace(**dict(dict(name=round(x * 10), p=np.array([x, y]), red=red, high=.8, alpha=1.), **more))


def test_orange_posts_in_a_row_stand_whether_their_line_is_known_or_not(core):
  def stands(*posts):
    road = Straight()
    road.posts.posts = list(posts)
    road.go(3., [.1, .9, .9, .1], [None, ('solid', 'white'), ('solid', 'white'), None])
    road.tidy.standing(road)
    return sorted(road.tidy.stand, key=lambda q: q[1][0])
  row = [post(x, 6.4 + .3 * (n % 2)) for n, x in enumerate((8., 11., 14., 17.))]
  assert [k for _, _, k, *_ in stands(*row)] == [-1] * 4                     # nothing is known of a line there
  assert not stands(row[0], row[3]) and not stands(*(post(x, 6.4, red=0.) for x in (8., 11., 14., 17.)))
  assert len(stands(*row, post(11.6, 6.5), post(14.5, 6.3))) == 4              # and nobody plants them so close


def test_a_white_post_has_to_stay_where_it_is_while_we_come_nearer():
  from openpilot.selfdrive.carrot.road_marks.posts import Post
  white, orange = (Post(n, np.array([20., 3.]), 1., .8, red, 20.) for n, red in enumerate((0., .6)))
  for one in (white, orange):
    one.hits = 5
  assert orange.sure and not white.sure
  white.last = 17.
  assert white.sure
