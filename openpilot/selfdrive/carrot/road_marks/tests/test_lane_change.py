"""The road beside us while we change lanes: it goes to the other side, one lane and no more, without a leap and without a gap."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.beside import SOLID, TOP, YELLOW_ONE, Sides
from openpilot.selfdrive.carrot.road_marks.road import AT, Road
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, Tidy

WIDTH, SPEED, STEP = 3.4, 15., .2
X = np.linspace(0, 100, 33)


class Drive:
  """Over to the next lane in some seconds. The model: right about where the lines are, as long as it is sure of them; that they run across
  it tells too little of it, and in the midst of the change it has them where they would be in the middle of a lane, not sure at all."""
  def __init__(self, to, told='model', back=False, paint=False, seconds=4., speed=SPEED, step=STEP, dim=False, tells=1):
    """dim: the model is sure of nothing all the while; tells: how often it is told what there is, for each look"""
    self.pace, self.step, self.dim, self.tells = speed, step, dim, tells
    self.tidy, self.to, self.told, self.back, self.paint, self.seconds = Tidy(), to, told, back, paint, seconds
    self.time, self.pose, self.speed, self.signal, self.changes, self.plan = 0., np.zeros(3), speed, 0, 0, None
    self.lines, self.posts = [('solid', 'white')] * 4, SimpleNamespace(posts=[])
    self.road = SimpleNamespace(sides=Sides(), count=0, index=0, found=[], changed=lambda n: None)

  def ahead(self, p):
    c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
    d = np.asarray(p, float) - self.pose[:2]
    return np.stack([c * d[..., 0] + s * d[..., 1], c * d[..., 1] - s * d[..., 0]], -1)

  def world(self, x, y):
    c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
    return np.stack([self.pose[0] + c * x - s * y, self.pose[1] + s * x + c * y], -1)

  def lane(self, line):
    return line

  def sure(self, line, style):
    return True

  def turning(self, k):
    return False

  def doubted(self, k):
    return False

  def side(self, t):
    """m to the left that the car is of where it was, at t s of the change"""
    if self.back:                                 # as far as onto the line, and back; not that far when nobody tells of it
      return self.to * WIDTH * (.35 if self.told == 'nobody' else .45) * np.sin(np.pi * np.clip(t / self.seconds, 0, 1)) ** 2
    s = np.clip(t / self.seconds, 0, 1)
    return self.to * WIDTH * s * s * (3 - 2 * s)

  def go(self):
    """(how far to the left of the car the middle of the lane it was in is told; how far it is; how many lanes over), at each look"""
    said, over = [], 0
    for n in range(round(12 / self.step)):
      t = self.stand(n * self.step)
      y, slope = self.side(t), math.tan(self.pose[2])
      on = 0 < t < self.seconds
      self.signal, self.changes = self.to * (on and self.told == 'driver'), self.to * (on and self.told == 'model')
      off = y - WIDTH * round(y / WIDTH)          # of the lane we are in now
      sure = abs(off) < .3 * WIDTH and not (self.dim and on)
      at = [(1.5 - k) * WIDTH - (off if sure else 0.) for k in range(4)]
      lines = [v - (.4 if on else 1.) * slope * X for v in at]
      self.road.found = [(v * WIDTH - y, .5, .5) for v in (-1.5, -.5, .5, 1.5)] if self.paint else []
      far = np.full(33, 40.)
      over += self.tidy.follow(self, X, lines, [.1, .9, .9, .1] if sure else [.05] * 4, [far, -far], [2., 2.], self.pace * self.step)
      told = self.tidy.tell(self)
      if t < -1:                                  # it is only coming up
        continue
      center = np.array(told['center']).reshape(-1, 2)
      assert len(told['lines']) >= 2
      here = -float(np.interp(0., ALONG, center[:, 1]))
      said.append((here - over * WIDTH, -y, over))
      for k in range(1, self.tells):              # it is told in between, too, of where the car is by then
        self.stand((n + k / self.tells) * self.step)
        self.tidy.tell(self)
    return np.array(said)

  def stand(self, now):
    t = now - 3
    slope = float(self.side(t + .05) - self.side(t - .05)) / .1 / self.pace
    self.time, self.pose = now, np.array([self.pace * now, self.side(t), math.atan(slope)])
    return t


@pytest.mark.parametrize('paint', [False, True])
@pytest.mark.parametrize('told', ['model', 'driver', 'nobody'])
@pytest.mark.parametrize('to', [1, -1])
def test_the_road_goes_to_the_other_side_with_the_change(to, told, paint):
  said = Drive(to, told, paint=paint).go()
  assert said[-1, 2] == to and (np.diff(said[:, 2]) * to >= 0).all()      # one lane, once
  assert np.abs(said[:, 0] - said[:, 1]).max() < (.5 if paint else 1.2) and np.abs(np.diff(said[:, 0])).max() < .6
  assert abs(said[-1, 0] - said[-1, 1]) < .15


@pytest.mark.parametrize('told', ['model', 'driver', 'nobody'])
@pytest.mark.parametrize('to', [1, -1])
def test_a_change_that_is_given_up_counts_nothing(to, told):
  said = Drive(to, told, back=True).go()
  assert not said[:, 2].any() and abs(said[-1, 0]) < .15


@pytest.mark.parametrize('told, speed', [('model', 5.), ('model', 6.), ('model', 25.), ('driver', 6.), ('driver', 8.), ('driver', 25.)])
@pytest.mark.parametrize('to', [1, -1])
def test_a_change_that_is_given_up_counts_nothing_at_any_speed(to, told, speed):
  drive = Drive(to, told, back=True, speed=speed, step=.5, tells=5)
  drive.road.sides.told = [1, 1]
  said = drive.go()
  assert not said[:, 2].any() and abs(said[-1, 0]) < .15


@pytest.mark.parametrize('late', [.1, .2, .3, .4])
@pytest.mark.parametrize('told, speed', [('model', 5.), ('model', 6.), ('model', 25.), ('driver', 5.), ('driver', 6.), ('driver', 8.), ('driver', 25.)])
@pytest.mark.parametrize('to', [1, -1])
def test_a_change_that_is_given_up_counts_nothing_whenever_we_look(to, told, speed, late):
  drive = Drive(to, told, back=True, speed=speed, step=.5, tells=5)
  stand = drive.stand
  drive.stand = lambda now: stand(now + late)
  said = drive.go()
  assert not said[:, 2].any() and abs(said[-1, 0]) < .15 and np.abs(np.diff(said[:, 0])).max() < 1.2


@pytest.mark.parametrize('speed, every', [(5., STEP), (25., STEP), (5., .75), (5., 1.)])
def test_lines_that_nobody_sees_are_let_go_after_some_seconds_however_slowly_we_drive_and_seldom_we_look(speed, every):
  drive, last = Drive(1, speed=speed), None
  far = np.full(33, 40.)
  for n in range(round(14. / every)):
    drive.stand(n * every - 100.)
    drive.time, drive.signal = n * every, 1
    lines, probs = [np.full(33, (1.5 - k) * WIDTH) for k in range(4)], [.1, .9, .9, .1] if n * every < 4. else [.05] * 4
    drive.tidy.follow(drive, X, lines, probs, [far, -far], [2., 2.], speed * every)
    if drive.tidy.tell(drive)['lines']:
      last = n * every - 4.
  assert 3.9 < last < 7.


@pytest.mark.parametrize('to', [1, -1])
@pytest.mark.parametrize('speed', [15., 25., 33.])
def test_the_road_is_there_all_the_while_when_the_model_sees_no_lines(speed, to):
  assert Drive(to, speed=speed, dim=True).go()[-1, 2] == to       # (go: there are lines at each look)


@pytest.mark.parametrize('to', [1, -1])
def test_the_lines_and_the_lane_that_we_are_in_change_at_the_same_time(to):
  drive = Drive(to)
  road = Road.__new__(Road)
  road.sides, road.found = Sides(), []
  road.sides.told, road.sides.sure = [1, 1], [True, True]
  drive.road, tell = road, drive.tidy.tell

  def told(marks):
    out = tell(marks)
    places = {line['place'] for line in out['lines'] if line['alpha'] > .3}
    assert not places or (min(places), max(places)) == (1 - road.index, 1 - road.index + 3)
    return out
  drive.tidy.tell = told
  assert drive.go()[-1, 2] == to and (road.count, road.index) == (3, 2 - to)


@pytest.mark.parametrize('tells', [1, 2, 4])
def test_the_paint_goes_by_whole_however_often_the_road_is_told(tells):
  drive = Drive(1, tells=tells)
  going, gone = drive.tidy.going, []
  follow = drive.tidy.follow

  def looked(marks, *args):
    by = going(marks, X)
    if by:
      gone.append((marks.time, by[0], marks.pose[1]))
    return follow(marks, *args)
  drive.tidy.follow = looked
  drive.go()
  for (t0, _, y0), (t1, by, y1) in zip(gone, gone[1:], strict=False):
    assert t1 - t0 > .3 or by == pytest.approx(y0 - y1, abs=.03)


@pytest.mark.parametrize('to', [1, -1])
def test_what_looks_like_a_line_does_not_hold_the_road_back(to):
  """The bars of a crosswalk: a line that is always a little beside ours, on the side that we go to."""
  drive = Drive(to)
  follow = drive.tidy.follow

  def misled(marks, *args):
    if marks.changes:
      drive.road.found = [(drive.tidy.at(0.)[0] + WIDTH / 2 + to * .25 * WIDTH, .5, .5)]
    return follow(marks, *args)
  drive.tidy.follow = misled
  assert drive.go()[-1, 2] == to


def test_a_turn_is_no_change_of_lanes():
  tidy = Tidy()
  tidy.middle, tidy.pose = .3 * ALONG, np.zeros(3)
  tidy.changing(SimpleNamespace(time=1., speed=SPEED, signal=1, changes=0))
  assert not tidy.over


def test_the_marks_of_the_road_are_counted_from_the_next_lane():
  road = Road.__new__(Road)
  road.sides = sides = Sides()
  sides.told, sides.sure = [1, 1], [True, True]
  sides.lines[TOP - 1, YELLOW_ONE] = sides.lines[TOP + 2, SOLID] = 5.
  assert (road.count, road.index) == (3, 2) and (sides.line(-1), sides.line(2)) == (('solid', 'yellow'), ('solid', 'white'))
  road.changed(1)                                 # to the left: one less there, one more to the right
  assert (road.count, road.index) == (3, 1) and (sides.line(0), sides.line(3)) == (('solid', 'yellow'), ('solid', 'white'))
  road.changed(1)                                 # there was no lane: it is not known then
  assert (road.count, road.index) == (0, 0)


def test_the_paint_goes_with_the_road():
  road = Road.__new__(Road)
  road.paint = np.exp(-(AT - 1.) ** 2 / .02)
  road.tint, road.known, road.band = np.zeros(len(AT)), np.ones(len(AT)), road.paint.copy()
  road.move(.8)
  assert AT[np.argmax(road.paint)] == AT[np.argmax(road.band)] == pytest.approx(1.8, abs=.06)


def bent(signal, radius, speed):
  """The signal burns while we stay in the middle of our lane, round a bend. radius: to the left"""
  drive, worst = Drive(1, speed=speed), 0.
  x = 192 * (np.arange(33) / 32) ** 2
  for n in range(60):
    drive.time, at = n * STEP, speed * (n * STEP - 3)
    drive.signal, turn = signal * (n > 8), max(at, 0) / radius
    drive.pose = np.array([min(at, 0) + radius * np.sin(turn), radius * (1 - np.cos(turn)), turn])
    ahead = np.linspace(-20, 170, 191) + at
    turns = np.maximum(ahead, 0) / radius
    seen = []
    for k in range(4):
      off = (1.5 - k) * WIDTH
      p = drive.ahead(np.stack([np.minimum(ahead, 0) + (radius - off) * np.sin(turns), radius - (radius - off) * np.cos(turns)], 1))
      keep = np.append(True, np.diff(np.maximum.accumulate(p[:, 0])) > .01)
      seen.append(np.interp(x, p[keep, 0], p[keep, 1]))
    far = np.full(33, 40.)
    assert not drive.tidy.follow(drive, x, seen, [.1, .9, .9, .1], [far, -far], [2., 2.], speed * STEP), f'{drive.time:.1f} s'
    told = drive.tidy.tell(drive)
    center = np.array(told['center']).reshape(-1, 2)
    if n > 9:
      assert len(told['lines']) >= 2, f'{drive.time:.1f} s'
      worst = max(worst, abs(-np.interp(15., ALONG, center[:, 1]) - np.interp(15., x, (seen[1] + seen[2]) / 2)))
  return worst


@pytest.mark.parametrize('radius, speed', [(400., 25.), (-400., 25.), (80., 10.), (-80., 10.)])
@pytest.mark.parametrize('signal', [1, -1])
def test_a_bend_is_no_change_of_lanes(signal, radius, speed):
  assert bent(signal, radius, speed) < bent(0, radius, speed) + .1


def test_beyond_a_crossing_the_next_lanes_are_seen_anew():
  """Before it there is a lane for turning beside ours, and the yellow line is beyond that; after it the yellow line is the next one, and at first
  a car hides it."""
  drive, far, told, forgot = Drive(1, speed=10.), np.full(33, 40.), {}, []
  drive.beyond = lambda turned: forgot.append(drive.time)
  lines = [np.full(33, (1.5 - k) * WIDTH) for k in range(4)]
  for n in range(110):
    drive.stand(n * STEP - 100.)
    drive.time = t = n * STEP
    drive.road.sides.told = [2, 0] if t < 6 else [None, None]
    drive.road.sides.lines[TOP - 2, YELLOW_ONE] = 5. * (t < 6)
    drive.lines = [None if 12 < t < 15 else ('dashed', 'white') if t < 12 else ('solid', 'yellow'), ('dashed', 'white'), ('solid', 'yellow'), None]
    probs = [.6, .9, .9, .1] if t < 6 else [.05] * 4 if t < 12 else [.1 if t < 15 else .6, .9, .9, .1]
    drive.tidy.follow(drive, X, lines, probs, [far, -far], [2., 2.], 10. * STEP)
    told[round(t, 1)] = {line['place']: (line['style'], line['color']) for line in drive.tidy.tell(drive)['lines'] if line['alpha'] > .5}
  assert told[5.] == {-2: ('solid', 'yellow'), -1: ('dashed', 'white'), 0: ('dashed', 'white'), 1: ('solid', 'yellow')}
  assert not told[11.8] and len(forgot) == 1 and 11.9 < forgot[0] < 12.3
  assert all(told[t] == {0: ('dashed', 'white'), 1: ('solid', 'yellow')} for t in (13., 14., 14.8))
  assert told[16.] == {-1: ('solid', 'yellow'), 0: ('dashed', 'white'), 1: ('solid', 'yellow')}


@pytest.mark.parametrize('signal, still', [(0, False), (1, True)])
def test_when_nobody_says_that_we_go_over_the_model_is_soon_believed_again(signal, still):
  """the lanes were taken to be elsewhere, a third of one aside: by that alone we may be going over"""
  drive, far = Drive(1), np.full(33, 40.)
  lines = [np.full(33, (1.5 - k) * WIDTH) for k in range(4)]
  for n in range(29):
    drive.stand(n * STEP - 100.)
    drive.time = n * STEP
    if n == 24:
      drive.tidy.middle, drive.signal = drive.tidy.middle - .36 * WIDTH, signal
    drive.tidy.follow(drive, X, lines, [.1, .9, .9, .1], [far, -far], [2., 2.], SPEED * STEP)
  assert (abs(drive.tidy.at(0.)[0]) > .2 * WIDTH) == still    # .8 s later
