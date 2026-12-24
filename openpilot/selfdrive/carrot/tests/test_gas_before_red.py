"""A gas pedal already down when the red comes (00000345 01:16:43, user request 2026-12-24)."""
from types import SimpleNamespace as NS

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot.tests.test_signal_road_policy import SM, make_planner
from openpilot.selfdrive.carrot.traffic_stop import GasBeforeRed, gas_before_red_supported

V = 41 / 3.6
TRAVERSE = NS(carFingerprint='CHEVROLET_TRAVERSE', openpilotLongitudinalControl=True)


def feed(g, seconds, **kw):
  kw = dict(dict(gas=False, brake=False, red=False, v_ego=V, stop_distance=95.), **kw)
  return [g.update(**kw) for _ in range(round(seconds / DT_MDL))]


def held(press=3.5, **kw):
  g = GasBeforeRed(DT_MDL)
  feed(g, 3.0, **kw)
  feed(g, press, gas=True, **kw)
  return g


def test_a_pedal_down_since_before_the_red_waits_for_its_release():
  g = held()
  assert all(feed(g, 1.9, gas=True, red=True))
  assert not any(feed(g, 0.95, red=True))
  assert all(feed(g, 0.25, gas=True, red=True))  # the same foot again
  assert not any(feed(g, 1.0, red=True))
  assert not any(feed(g, 0.25, gas=True, red=True))  # once only


@pytest.mark.parametrize('between,brake', [(1.6, False), (0.5, True)])
def test_a_later_press_or_one_after_the_brake_is_an_override(between, brake):
  g = held()
  feed(g, 1.0, gas=True, red=True)
  feed(g, between, red=True, brake=brake)
  assert not any(feed(g, 0.25, gas=True, red=True))


def test_a_press_that_is_held_after_the_release_is_an_override():
  g = held()
  feed(g, 1.0, gas=True, red=True)
  feed(g, 0.5, red=True)
  again = feed(g, 2.0, gas=True, red=True)
  assert again[:9] == [True] * 9 and not any(again[9:])  # shorter than 0.5 s


@pytest.mark.parametrize('kw', [dict(v_ego=29 / 3.6), dict(stop_distance=40.), dict(stop_distance=float('nan'))])
def test_slow_or_too_close_is_the_driver_going_through(kw):
  g = held()
  assert not any(feed(g, 0.5, gas=True, red=True, **kw))
  assert not any(feed(g, 1.0, gas=True, red=True))  # for as long as it is held


@pytest.mark.parametrize('quiet', [0.0, 1.0])
def test_a_press_over_a_red_or_just_after_one_is_an_override(quiet):
  g = GasBeforeRed(DT_MDL)
  feed(g, 1.0, red=True)
  feed(g, quiet)
  feed(g, 0.5, gas=True)
  assert not any(feed(g, 1.0, gas=True, red=True))


def test_a_press_that_comes_with_the_red_is_an_override():
  g = GasBeforeRed(DT_MDL)
  feed(g, 3.0)
  assert not any(feed(g, 1.0, gas=True, red=True))


def test_only_the_traverse_with_openpilot_longitudinal():
  assert gas_before_red_supported(TRAVERSE)
  assert not gas_before_red_supported(NS(carFingerprint='CHEVROLET_TRAVERSE', openpilotLongitudinalControl=False))
  assert not gas_before_red_supported(NS(carFingerprint='CHEVROLET_BOLT_EUV', openpilotLongitudinalControl=True))


# the state machine
class Drive:
  def __init__(self, monkeypatch, *, speed=V, distance=95., CP=TRAVERSE):
    self.p, _ = make_planner(monkeypatch, CP=CP)
    self.sm = SM(8, speed=speed, distance=distance)
    self.t = 100.

  def run(self, seconds, *, red, gas=False):
    self.sm['modelV2'].velocity.x = [V] + [2. if red else 15.] * 32
    self.sm['carState'].gasPressed = gas
    states, sounds = [], 0
    for _ in range(round(seconds / DT_MDL)):
      ctx = dict(now=self.t, enabled=False, valid=True, drive=True)
      self.p.update(self.sm, 60., 'acc', signal_context=ctx, start_context=ctx, prepare_context=dict(ctx, turning=False))
      self.t += DT_MDL
      states.append(self.p.xState.name)
      sounds += len(self.p.events.events)
    return states, sounds


def test_the_stop_begins_on_release_and_is_announced_once(monkeypatch):
  d = Drive(monkeypatch)
  d.run(3., red=False)
  d.run(3.5, red=False, gas=True)
  states, sounds = d.run(1.9, red=True, gas=True)
  assert set(states) == {'e2eCruise'} and sounds == 0 and d.p.traffic_starting_count == 0
  states, sounds = d.run(.95, red=True)
  assert set(states) == {'e2eStop'} and sounds == 1 and d.p.stop_dist < 100.
  states, sounds = d.run(.25, red=True, gas=True)
  assert set(states) == {'e2eStop'} and sounds == 0
  assert set(d.run(3., red=True)[0]) == {'e2eStop'}
  assert d.run(.2, red=True, gas=True)[0][-1] == 'e2eCruise' and d.p.traffic_starting_count > 9. / DT_MDL


def test_a_green_while_waiting_leaves_nothing_behind(monkeypatch):
  d = Drive(monkeypatch)
  d.run(3., red=False)
  d.run(1., red=False, gas=True)
  d.run(1., red=True, gas=True)
  d.run(1., red=False, gas=True)
  assert set(d.run(1., red=False)[0]) == {'e2eCruise'} and d.p.traffic_starting_count == 0


@pytest.mark.parametrize('kw', [dict(speed=25 / 3.6), dict(distance=35.)])
def test_going_through_still_turns_the_signals_off(monkeypatch, kw):
  d = Drive(monkeypatch, **kw)
  d.run(3., red=False)
  d.run(1., red=False, gas=True)
  d.run(.5, red=True, gas=True)
  assert d.p.xState.name == 'e2eCruise' and d.p.traffic_starting_count > 9. / DT_MDL


def test_a_press_during_the_stop_overrides_it_at_once(monkeypatch):
  d = Drive(monkeypatch)
  d.run(3., red=False)
  assert d.run(1., red=True)[0][-1] == 'e2eStop'
  assert set(d.run(.25, red=True, gas=True)[0]) == {'e2eCruise'} and d.p.traffic_starting_count > 9. / DT_MDL


@pytest.mark.parametrize('CP', [None, NS(carFingerprint='CHEVROLET_BOLT_EUV', openpilotLongitudinalControl=True)])
def test_other_cars_keep_the_override(monkeypatch, CP):
  d = Drive(monkeypatch, CP=CP)
  d.run(3., red=False)
  d.run(1., red=False, gas=True)
  d.run(1., red=True, gas=True)
  assert set(d.run(1., red=True)[0]) == {'e2eCruise'} and d.p.traffic_starting_count > 8. / DT_MDL


def test_a_stop_point_that_jumps_near_is_measured_as_it_is(monkeypatch):
  """115 m to 35 m while the pedal is down: 1.9 m/s^2 is needed, though the rate limited distance still says 95 m."""
  d = Drive(monkeypatch, distance=115.)
  d.run(3., red=False)
  d.run(1., red=False, gas=True)
  d.sm['modelV2'].position.x = [35. * i / 32 for i in range(33)]
  d.run(1.2, red=True, gas=True)
  assert set(d.run(1., red=True)[0]) == {'e2eCruise'} and d.p.traffic_starting_count > 8. / DT_MDL


def test_an_override_on_the_last_frame_with_the_pedal_down_counts(monkeypatch):
  """Codex review 2026-12-24: the frame that found the stop too hard only began it, and the release then kept it."""
  for frames in range(8, 20):
    d = Drive(monkeypatch, distance=115.)
    d.run(3., red=False)
    d.run(1., red=False, gas=True)
    d.sm['modelV2'].position.x = [35. * i / 32 for i in range(33)]
    d.run(frames * DT_MDL, red=True, gas=True)
    waiting = d.p._gas_waits_for_release or d.p.trafficState.name != 'red'
    d.run(.2, red=True)
    assert d.p.xState.name == ('e2eStop' if waiting else 'e2eCruise'), frames
    assert (d.p.traffic_starting_count > 9. / DT_MDL) is not waiting


def test_one_frame_of_gas_with_the_first_red_is_an_override(monkeypatch):
  def drive(frames):
    d = Drive(monkeypatch)
    d.run(3., red=False)
    d.run(frames * DT_MDL, red=True)
    return d

  frames = next(n for n in range(1, 40) if drive(n).p.trafficState.name == 'red')  # the light is debounced
  d = drive(frames - 1)
  assert d.run(DT_MDL, red=True, gas=True)[0] == ['e2eCruise'] and d.p.trafficState.name == 'red'
  assert set(d.run(1., red=True)[0]) == {'e2eCruise'} and d.p.traffic_starting_count > 8. / DT_MDL


def test_the_first_stop_distance_after_waiting_is_the_near_one(monkeypatch):
  d = Drive(monkeypatch, distance=115.)
  d.run(3., red=False)
  d.run(1., red=False, gas=True)
  d.sm['modelV2'].position.x = [55. * i / 32 for i in range(33)]
  assert set(d.run(.8, red=True, gas=True)[0]) == {'e2eCruise'}
  d.run(DT_MDL, red=True)
  assert d.p.xState.name == 'e2eStop' and d.p.stop_dist < 56.


def test_the_short_press_is_for_the_same_red_only(monkeypatch):
  d = Drive(monkeypatch)
  d.run(3., red=False)
  d.run(1., red=False, gas=True)
  d.run(1., red=True, gas=True)
  d.run(5., red=False, gas=True)
  d.run(.2, red=False)
  assert d.run(.5, red=True)[0][-1] == 'e2eStop'
  d.run(.25, red=True, gas=True)
  assert d.p.xState.name == 'e2eCruise' and d.p.traffic_starting_count > 9. / DT_MDL
