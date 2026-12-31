from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import model_lane_move as mlm

X = [float(x) for x in range(0, 65, 5)]


def line(offset, bend=0.0, spread=0.0):
  return NS(x=X, y=[offset + bend * x * x + spread * x for x in X])


def model(to=0.0, side='left', lanes=(1, 1), probs=(.9, .9, .9, .9), bend=0.0, turn=False, reach=60.0, spread=(0.0, 0.0)):
  """A 3.4 m lane that bends by `bend`, `lanes` more of them on each side; the path ends up `to` m to the `side` at 45 m.
  turn: it does not run on along the road, it bends off. spread: the lane's two lines run off sideways by so much a metre."""
  sign = -1.0 if side == 'left' else 1.0
  xs = [x for x in X if x <= reach]
  shape = (lambda x: (x / 40.0) ** 6 * to) if turn else (lambda x: to * (1 - np.cos(np.pi * min(x / 45.0, 1.0))) / 2 / .97)
  path = NS(x=xs, y=[float(sign * shape(x) + bend * x * x) for x in xs])
  return NS(position=path, laneLines=[line(o, bend, s) for o, s in ((-5.1, 0.0), (-1.7, spread[0]), (1.7, spread[1]), (5.1, 0.0))],
            laneLineProbs=list(probs), roadEdges=[line(-1.9 - 3.4 * lanes[0], bend), line(1.9 + 3.4 * lanes[1], bend)])


def car(**kw):
  return NS(**{**dict(leftBlinker=False, rightBlinker=False, hazardLights=False, standstill=False, steeringPressed=False, steeringTorque=0.0,
                      vEgo=50 / 3.6, steeringAngleDeg=3.0), **kw})


class Move(mlm.ModelLaneMove):
  def __init__(self):
    self.t = 1000.0
    super().__init__(clock=lambda: self.t)


def run(m, seconds, md, cs=None, steering=True, free=True, turn=0, turn_m=0.0, dt=DT_MDL):
  got = []
  for _ in range(round(seconds / dt)):
    m.t += dt
    got.append(m.update(md, cs or car(), steering, free, turn, turn_m))
  return got


@pytest.mark.parametrize('side,code', [('left', 1), ('right', 2)])
def test_towards_the_routes_turn_the_lamp_side_comes_within_a_third_of_a_second(side, code):
  got = run(Move(), 1.0, model(1.0, side), turn=code, turn_m=150.0)
  assert got.index(side) * DT_MDL == pytest.approx(mlm.START_S, abs=0.06)
  assert set(got) == {None, side}


@pytest.mark.parametrize('turn,turn_m', [(0, 0.0), (2, 150.0), (1, 900.0), (1, -20.0)])
def test_without_a_turn_that_way_ahead_the_path_has_to_leave_further(turn, turn_m):
  assert set(run(Move(), 1.0, model(1.0), turn=turn, turn_m=turn_m)) == {None}
  assert run(Move(), 1.0, model(1.6), turn=turn, turn_m=turn_m)[-1] == 'left'


@pytest.mark.parametrize('md', [
  model(0.0), model(0.6), model(0.0, bend=0.004), model(0.0, bend=-0.004),   # in its lane, on bends too
  model(3.0, lanes=(0, 1)),               # no lane there
  model(4.0, turn=True),                  # a turn
  model(3.0, probs=(.9, .9, .3, .9)),     # nothing to measure against
  model(3.0, probs=(.9, .02, .9, .9)),    # the line it would go over is not there
  model(3.0, reach=20.0),                 # the path ends early: it stops
  model(6.0, turn=True, reach=35.0),      # ... with a turn at its end
  model(0.0, spread=(0.0, 0.05)), model(0.0, spread=(-0.05, 0.05)), model(0.0, spread=(0.05, 0.0)),   # the lines run off, not the path
  model(float('nan')),
], ids=['straight', 'a little', 'right bend', 'left bend', 'road edge', 'turn', 'no far line', 'no near line', 'short path', 'short turn',
        'far line runs off', 'both run off', 'near line comes in', 'nan'])
def test_not_for(md):
  assert set(run(Move(), 2.0, md, turn=1, turn_m=100.0)) == {None}


def test_not_for_a_path_that_has_turned_back_by_the_horizon():
  md = model(0.0)
  md.position.y = [-0.12 * x if x <= 30 else -3.6 + 0.18 * (x - 30) for x in md.position.x]
  assert set(run(Move(), 2.0, md)) == {None}


def test_a_turn_the_other_way_of_a_bend_counts_from_the_line():
  assert run(Move(), 1.0, model(1.6, bend=0.003))[-1] == 'left'


@pytest.mark.parametrize('kw', [
  dict(cs=car(leftBlinker=True)), dict(cs=car(rightBlinker=True)), dict(cs=car(hazardLights=True)), dict(cs=car(standstill=True)),
  dict(cs=car(steeringPressed=True, steeringTorque=1.5)), dict(cs=car(vEgo=3.0)), dict(cs=car(steeringAngleDeg=-90.0)),
  dict(steering=False), dict(free=False),
])
def test_not_while(kw):
  assert set(run(Move(), 2.0, model(3.0), **kw)) == {None}


@pytest.mark.parametrize('steering', [True, False])
def test_the_hand_that_moved_the_car_over_is_remembered(steering):
  m = Move()
  run(m, 0.5, model(3.0), car(steeringPressed=True, steeringTorque=1.5), steering=steering)
  got = run(m, 4.0, model(3.0))
  assert got.index('left') * DT_MDL == pytest.approx(mlm.HAND_S + mlm.START_S, abs=0.11)


def test_it_goes_off_once_the_car_is_in_the_new_lane():
  m = Move()
  assert run(m, 2.5, model(2.0))[-1] == 'left'
  assert set(run(m, 1.0, model(2.0, probs=(.1, .1, .1, .1)))) == {'left'}   # no lines while it goes over
  got = run(m, 3.0, model(0.1))
  assert 0.9 < got.index(None) * DT_MDL < 1.1 and set(got[got.index(None):]) == {None}


def test_frames_without_the_lines_do_not_count_as_back_in_the_lane_or_the_other_way():
  m, blind = Move(), model(0.0, probs=(.1, .1, .1, .1))
  run(m, 3.5, model(2.0))
  run(m, DT_MDL, model(0.1))
  assert set(run(m, 2.0, blind)) == {'left'}
  run(m, DT_MDL, model(2.0, 'right'))
  run(m, 0.5, blind)
  assert run(m, DT_MDL, model(2.0, 'right')) == ['left']


def test_a_path_that_comes_straight_back_does_not_make_it_flicker():
  m = Move()
  run(m, 0.4, model(2.0))
  got = run(m, 5.0, model(0.0))
  off = got.index(None)
  assert 2.5 < off * DT_MDL < 3.1 and set(got[off:]) == {None}
  assert set(run(m, 0.9, model(2.0))) == {None}          # not again within AGAIN_S


def test_a_path_that_goes_the_other_way_ends_it_and_the_other_side_comes_up():
  m = Move()
  assert run(m, 0.4, model(2.0))[-1] == 'left'
  got = run(m, 1.5, model(2.0, 'right'))
  assert got.index(None) * DT_MDL < 0.45 and got.index('right') * DT_MDL < 0.8


def test_the_same_reading_lights_it_once_and_never_longer_than_its_limit():
  m = Move()
  got = run(m, 40.0, model(2.0))
  on = [i for i, s in enumerate(got) if s]
  assert (on[-1] - on[0]) * DT_MDL <= mlm.MAX_S and len(on) == on[-1] - on[0] + 1
  run(m, 0.2, model(0.0))              # back in its lane: the next one counts
  assert run(m, 0.5, model(2.0))[-1] == 'left'


@pytest.mark.parametrize('dt', [0.1, 0.05, 0.02])
def test_its_times_do_not_depend_on_the_frame_rate(dt):
  got = run(Move(), 12.0, model(2.0), dt=dt)
  on = [i for i, s in enumerate(got) if s]
  assert on[0] * dt == pytest.approx(mlm.START_S, abs=0.11) and (on[-1] - on[0]) * dt == pytest.approx(mlm.MAX_S, abs=0.11)


def test_what_was_seen_before_a_gap_does_not_count():
  m = Move()
  run(m, 0.2, model(2.0))
  m.t += 1.8
  assert set(run(m, 0.2, model(2.0))) == {None}
  run(m, 0.3, model(2.0))
  m.t += 1.0
  assert run(m, 0.05, model(2.0)) == [None]


@pytest.mark.parametrize('kw', [
  dict(cs=car(leftBlinker=True)), dict(cs=car(rightBlinker=True)), dict(steering=False), dict(free=False),
  dict(cs=car(steeringPressed=True, steeringTorque=-1.5)),   # a hand against it
  dict(cs=car(steeringAngleDeg=-85.0)),                      # the wheel is turned the other way
])
def test_ends_at_once(kw):
  m = Move()
  assert run(m, 0.5, model(2.0))[-1] == 'left'
  got = run(m, 0.1, model(2.0), **kw)
  assert got[0] is None


@pytest.mark.parametrize('cs', [car(steeringPressed=True, steeringTorque=1.5), car(steeringAngleDeg=60.0)], ids=['a hand', 'the wheel'])
def test_what_goes_along_with_it_does_not_end_it(cs):
  m = Move()
  run(m, 0.5, model(2.0))
  assert run(m, 1.0, model(2.0), cs)[-1] == 'left'


@pytest.mark.parametrize('md', [NS(), NS(position=NS(x=[], y=[]), laneLines=[], laneLineProbs=[], roadEdges=[]), None])
def test_a_model_without_lines_never_stops_the_driving_process(md):
  assert set(run(Move(), 0.5, md)) == {None}


def test_the_real_message():
  from openpilot.cereal import log
  md, src = log.Event.new_message().init('modelV2'), model(2.0)
  md.position.x, md.position.y = src.position.x, src.position.y
  for name, lines in (('laneLines', src.laneLines), ('roadEdges', src.roadEdges)):
    out = md.init(name, len(lines))
    for o, i in zip(out, lines, strict=True):
      o.x, o.y = i.x, i.y
  md.laneLineProbs = src.laneLineProbs
  got = run(Move(), 0.5, md)
  md.meta.modelLaneChange = got[0] or 'none'
  assert str(md.meta.modelLaneChange) == 'none'
  md.meta.modelLaneChange = got[-1] or 'none'
  assert str(md.meta.modelLaneChange) == 'left'
