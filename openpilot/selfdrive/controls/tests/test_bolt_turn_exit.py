"""Bolt EUV out of a slow turn (2026-12-28, inside TurnExitDamp): the finished command is eased toward nothing, the one
holding the wheel in the turn (never below 30 %) once the target has come down and falls on, the returning one as the wheel
comes up to its target with no next turn in sight. Only on the Bolt fingerprints, below 30 km/h, with the switch on and the
driver's hands off (back over 0.1 s when they take the wheel). It never turns the command round or makes it larger, never
moves it faster than 0.1 s for all of it, and with the same inputs (steer_limited_by_controls too) the controller's own terms
and target are those of a controller without it on every update."""
import itertools
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_turn_exit_damp import build, have, logged, run, same, unwind

BOLTS = ["CHEVROLET_BOLT_ACC_PEDAL", "CHEVROLET_BOLT_EUV", "CHEVROLET_BOLT_CC"]
NAME = BOLTS[0]
MOVE, FREE = round(lt.TURN_EXIT_EASE_MOVE / lt.DT_CTRL), round(lt.TURN_EXIT_EASE_FREE / lt.DT_CTRL)   # updates


def ahead(deg):
  return {1.0: (deg, deg), -1.0: (deg, deg)}


def planner(plan):
  count = itertools.count()
  return lambda *_: ahead(plan(next(count)) if callable(plan) else plan)


def both(v_kph, path, name=NAME, on=True, plan=None, **kw):
  """(with the Bolt part, without it): the same controller, TurnExitDamp on in both unless on=False. The model's path keeps
  the request of the moment, or plan (deg of wheel, either way) all along, or a function of the update giving it."""
  out = []
  for part in (True, False):
    lc, CP = build(on, name)
    assert lc.turn_exit_ease_car == (name in BOLTS)
    lc.turn_exit_ease_car = lc.turn_exit_ease_car and part
    lc.curve_free_part = lambda *_: 0.0   # the part for faster curves, see test_bolt_curve_free.py
    if plan is not None:
      lc.planned_angles = planner(plan)
    out.append(run(lc, CP, v_kph, path, **kw))
  return out


def only_eased(new, old):
  """Every update between nothing and the command without the part, everything behind the command untouched."""
  assert [(n[2], n[3], n[4]) for n in new] == [(o[2], o[3], o[4]) for o in old]
  assert all(logged(n) for n in new)
  # no jump the old one has not, but for a target jumping into a next turn (20 deg of it: the whole command at once)
  for (n0, *_), (n1, *_), (o0, *_, d0), (o1, *_, d1) in zip(new, new[1:], old, old[1:], strict=False):
    assert abs(n1 - n0) <= abs(o1 - o0) + max(abs(o0), abs(o1)) * (1 / FREE + abs(d1 - d0) / lt.TURN_EXIT_DAMP_NEXT_TURN) + 1e-9
  return all(min(0.0, o[0]) <= n[0] <= max(0.0, o[0]) for n, o in zip(new, old, strict=True))


def wander(seed, n=600):
  """A wheel and a request going anywhere: up to 200 deg and 500 deg/s, the request up to 3 m/s^2, steps in it too."""
  rng = np.random.default_rng(seed)
  t = np.arange(n) * 0.01
  ang = sum(rng.uniform(10, 70) * np.sin(2 * np.pi * rng.uniform(0.1, 1.2) * t + rng.uniform(0, 6.3)) for _ in range(3))
  req = sum(rng.uniform(0.2, 1.0) * np.sin(2 * np.pi * rng.uniform(0.1, 1.2) * t + rng.uniform(0, 6.3)) for _ in range(3))
  req += np.where(t > rng.uniform(1, 5), rng.uniform(-1, 1), 0.0)
  return [(float(a), float(r), float(d)) for a, r, d in zip(ang, np.gradient(ang, 0.01), req, strict=True)]


@pytest.mark.parametrize("name", BOLTS + ["CHEVROLET_TRAVERSE", "CHEVROLET_MALIBU_ASCM", "CHEVROLET_TRAILBLAZER", "CHEVROLET_VOLT"])
def test_only_on_the_bolts(name):
  have(name)
  new, old = both(20, unwind(fade=15), name)
  assert same(new, old) == (name not in BOLTS)
  assert only_eased(new, old)


@pytest.mark.parametrize("v_kph", [5, 18, 28, 36])
@pytest.mark.parametrize("seed", range(4))
def test_only_ever_eases_the_command(v_kph, seed):
  path = wander(seed)
  pressed = [200 <= k < 260 or 400 <= k < 405 for k in range(len(path))]
  new, old = both(v_kph, path, pressed=pressed)
  assert only_eased(new, old)
  # never against the driver's hands, the whole command back over FREE
  assert same(new[200 + FREE:260], old[200 + FREE:260])


@pytest.mark.parametrize("ang, rate, des, ahead, expect", [   # a command to the right (s = -1), mirrored below
  (100.0, -200.0, 0.0, 0.0, 0.0),      # 0.5 s to the target: nothing off
  (50.0, -200.0, 0.0, 0.0, 0.5),       # 0.25 s: half
  (20.0, -200.0, 0.0, 0.0, 1.0),       # 0.1 s: all of it
  (3.0, -200.0, 0.0, 0.0, 1.0),        # and it stays so up to centre
  (50.0, -200.0, 80.0, 0.0, 1.0),      # already past a target on the same side
  (-20.0, -200.0, 0.0, 0.0, 1.0),      # on past centre and target: not pushed further
  (13.5, -90.0, 0.0, 0.0, 5 / 12),     # half way in with the wheel rate, 0.15 s
  (50.0, -60.0, 0.0, 0.0, 0.0),
  (20.0, 200.0, 0.0, 0.0, 0.0),        # a command against the turning stays
  (30.0, -200.0, 10.0, 100.0, 0.5 + 0.5 / 3),   # the target moving on at 100 deg/s: 0.2 s to it, not 0.1
  (30.0, -200.0, 10.0, 190.0, 0.0),   # hardly closing in
  (30.0, -200.0, 10.0, 0.0, 1.0),
  (-10.0, -200.0, -15.0, 0.0, 0.0),    # turning in from near centre
])
def test_easing_the_returning_command(ang, rate, des, ahead, expect):
  assert lt.turn_exit_return(-1.0, ang, rate, des, ahead) == pytest.approx(expect, abs=1e-6)
  assert lt.turn_exit_return(1.0, -ang, -rate, -des, ahead) == pytest.approx(expect, abs=1e-6)


@pytest.mark.parametrize("ang, rate, des, des_rate, fallen, expect", [   # a command to the left, mirrored below
  (100.0, 0.0, 100.0, -25.0, 1.0, 0.6),     # 15 deg/s of it count: 6 deg ahead in 0.4 s
  (100.0, 0.0, 103.0, -25.0, 1.0, 0.3),     # the wheel still 3 deg short
  (100.0, 0.0, 106.0, -25.0, 1.0, 0.0),     # not there yet even in 0.4 s
  (100.0, 0.0, 60.0, -110.0, 1.0, 1.0),
  (100.0, 0.0, 60.0, -110.0, 0.1, 0.0),     # down by a tenth only: a dip
  (100.0, 0.0, 60.0, -110.0, 0.175, 0.5),
  (100.0, 0.0, 60.0, -110.0, 0.25, 1.0),
  (100.0, 0.0, 60.0, -10.0, 1.0, 0.0),      # as good as steady
  (100.0, 0.0, 60.0, 110.0, 1.0, 0.0),      # rising
  (9.8, 0.0, 19.35, -110.0, 1.0, 0.0),      # well short of the target: no further ahead than 30 % of it
  (100.0, 25.0, 60.0, -110.0, 1.0, 0.5),    # still turning in
  (100.0, 40.0, 60.0, -110.0, 1.0, 0.0),
  (100.0, -90.0, 60.0, -110.0, 1.0, 0.5),   # the wheel on its way back: this command slows it
  (100.0, -120.0, 60.0, -110.0, 1.0, 0.0),
  (5.0, 0.0, 0.0, -110.0, 1.0, 0.25),       # near centre: fades out
  (-5.0, 0.0, -20.0, -110.0, 1.0, 0.0),     # the wheel on the other side
])
def test_easing_the_holding_command(ang, rate, des, des_rate, fallen, expect):
  assert lt.turn_exit_hold(1.0, ang, rate, des, des_rate, fallen) == pytest.approx(expect, abs=1e-6)
  assert lt.turn_exit_hold(-1.0, -ang, -rate, -des, -des_rate, fallen) == pytest.approx(expect, abs=1e-6)


def left(lc, v=5.0, steer=-1.0, ang=20.0, rate=-200.0, des=0.0, off=0.0, share=1.0, plan=0.0):
  return lc.turn_exit_left(NS(vEgo=v, steeringAngleDeg=ang, steeringRateDeg=rate), steer, des, off, share, ahead(plan))


def eased():
  lc, _ = build(True, NAME)
  for _ in range(MOVE):
    out = left(lc)
  assert out == pytest.approx(0.0, abs=1e-9)
  return lc


def test_the_share_moves_gradually():
  lc, _ = build(True, NAME)
  out = [left(lc) for _ in range(MOVE)]
  assert out[0] == 0.0   # a new command starts from its own easing
  left(lc, rate=0.0)
  assert left(lc, rate=0.0) == pytest.approx(2 / FREE) and left(lc) == pytest.approx(2 / FREE - 1 / MOVE)
  assert left(eased(), steer=0.5) == 1.0   # to the other side: braking the wheel, all of it at once
  assert left(eased(), ang=25.0, off=5.0, des=5.0) == pytest.approx(0.0, abs=1e-9)   # measured from the angle offset


@pytest.mark.parametrize("v_kph, share", [(21.9, 0.0), (26, 0.5), (30, 1.0), (39.9, 1.0)])
def test_less_from_22_and_none_from_30_kph(v_kph, share):
  lc = eased()
  assert left(lc, v=v_kph / 3.6) == pytest.approx(min(share, 1 / FREE), abs=1e-6)   # there over FREE
  assert [left(lc, v=v_kph / 3.6) for _ in range(MOVE)][-1] == pytest.approx(share, abs=1e-6)


def test_from_40_kph_on_the_plain_command_whatever_went_before():
  for v in (40 / 3.6, 80 / 3.6):
    lc = eased()
    assert left(lc, v=v) == 1.0 and lc.exit_off == (0.0, 0.0)


@pytest.mark.parametrize("kw, expect", [   # after easing it to nothing
  ({"des": -10.0}, 0.5), ({"des": -20.0}, 1.0), ({"des": -24.0}, 1.0),   # the target into the next turn
  ({"ang": -60.0, "des": -50.0}, 1.0),   # turned in past its target: no turn exit
])
def test_asked_into_a_next_turn_the_whole_command_at_once(kw, expect):
  assert left(eased(), **kw) == pytest.approx(expect, abs=0.11)   # the target's own step counts as moving on for a moment


@pytest.mark.parametrize("plan, expect", [(20.0, 0.0), (30.0, 0.5), (40.0, 1.0), (math.inf, 1.0), (-90.0, 0.0)])
def test_a_next_turn_in_the_models_path(plan, expect):
  lc = eased()
  assert left(lc, plan=plan) == pytest.approx(min(expect, 1 / FREE), abs=0.03)   # over FREE, from the start it was never eased
  assert min(left(lc, plan=plan) for _ in range(MOVE)) >= min(expect, 1 / FREE) - 0.03
  assert left(lc, plan=plan) == pytest.approx(expect, abs=1e-6)


def test_the_models_path_losing_the_next_turn_for_a_moment():
  lc, _ = build(True, NAME)
  for plan, n in ((90.0, 50), (0.0, 10), (90.0, 20)):   # gone for 0.1 s: nothing off
    assert all(left(lc, plan=plan) == 1.0 for _ in range(n))
  out = [left(lc) for _ in range(60)]   # gone for good: from 0.2 s on, all of it by 0.5 s
  assert out[19] == 1.0 and out[25] < 1.0 and out[50] == pytest.approx(0.0, abs=1e-9)
  assert max(a - b for a, b in zip(out, out[1:], strict=False)) <= 1 / MOVE + 1e-9


@pytest.mark.parametrize("v_kph", [10, 18, 21])
@pytest.mark.parametrize("plans", [(61.0, 44.47), (61.0, 27.98), (0.0, 67.06), (math.inf, 0.0), (30.0, 25.0)])
@pytest.mark.parametrize("held", [1, 5, 20])
def test_no_jump_from_the_models_path_alone(v_kph, plans, held):
  """The request steady, the wheel coming back at 200 deg/s, only the model's path changing, and the driver taking the wheel."""
  path = [(180.0 - 2.0 * k, -200.0, 0.0) for k in range(120)]
  for grab in (999, 80, 85):
    new, old = both(v_kph, path, plan=lambda k: plans[k // held % 2], pressed=[k >= grab for k in range(120)])
    assert only_eased(new, old)


def test_no_jump_speeding_up_as_the_driver_takes_the_wheel():
  for v0 in (21.0, 25.0, 29.5, 30.0, 39.9):
    lc = eased()
    was = 0.0
    for k in range(20):
      out = left(lc, v=(v0 + 0.05 * k) / 3.6, share=0.0 if k >= 5 else 1.0)
      assert abs(out - was) <= 1 / FREE + 1e-9 or v0 + 0.05 * k >= 40
      was = out


def test_the_angles_the_model_plans():
  from opendbc.car.vehicle_model import VehicleModel
  lc, CP = build(True, NAME)
  VM, CS, T = VehicleModel(CP.as_reader()), NS(vEgo=5.0), lt.ModelConstants.T_IDXS
  target = -math.degrees(VM.get_steer_from_curvature(-0.8 / 25, 5.0, 0.0))   # 0.8 m/s^2 to the right
  def plan(y):
    out = lc.planned_angles(CS, VM, 0.0, None if y is None else NS(acceleration=NS(y=y)))
    return *out[1.0], *out[-1.0]
  near = pytest.approx
  assert target > 30 and plan([0.8] * 33) == near((-target, -target, target, target))   # y is right positive
  assert plan([0.8 if 0.9 < t < 1.2 else 0.0 for t in T]) == near((0.0, 0.0, target, target), abs=1e-9)   # anywhere in 1.2 s
  assert plan([-0.8 if 0.9 < t < 1.2 else 0.0 for t in T]) == near((target, target, 0.0, 0.0), abs=1e-9)
  assert plan([0.8 if t > 1.2 else 0.0 for t in T]) == near((0.0,) * 4, abs=1e-9)   # later does not count
  assert plan([0.8 if t < 0.4 else 0.4 for t in T]) == near((-target / 2, -target / 2, target, target / 2))   # the second from 0.4 s on
  for bad in (None, [], [0.0], [0.0] * 8, [0.0] * 32, [float("nan")] * 33, [0.0] * 32 + [float("inf")]):   # no whole path
    assert plan(bad) == (math.inf,) * 4


@pytest.mark.parametrize("name", ["v", "steer", "ang", "rate", "des", "off"])
@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_the_whole_command_at_once_with_an_input_that_is_not_finite(name, bad):
  lc = eased()
  assert left(lc, **{name: bad}) == 1.0
  assert lc.exit_des is None and lc.exit_off == (0.0, 0.0) and lc.exit_des_rate == 0.0
  assert math.isfinite(left(lc))


def test_continuous_in_the_angles_and_rates():
  grids = {"angle": np.arange(-120.0, 120.0, 0.02), "rate": np.arange(-400.0, 400.0, 0.1), "angle_des": np.arange(-120.0, 120.0, 0.02),
           "des_rate": np.arange(-300.0, 300.0, 0.1), "ahead": np.arange(0.0, 300.0, 0.1), "fallen": np.arange(0.0, 1.0, 0.001)}
  rng = np.random.default_rng(1)
  for _ in range(8):
    at = {"angle": rng.uniform(-100, 100), "rate": rng.uniform(-350, 350), "angle_des": rng.uniform(-60, 60)}
    for f, more in ((lt.turn_exit_hold, {"des_rate": rng.uniform(-200, 200), "fallen": rng.uniform(0, 0.5)}),
                    (lt.turn_exit_return, {"ahead": rng.uniform(0, 100)})):
      for name in (*at, *more):
        for s in (1.0, -1.0):
          off = np.array([f(s, **{**at, **more, name: x}) for x in grids[name]])
          assert off.min() >= 0.0 and off.max() <= 1.0
          if name != "ahead":   # as good as a step where the wheel hardly closes in on the target; the share moves over FREE
            assert np.abs(np.diff(off)).max() < 0.03


@pytest.mark.parametrize("side", [1.0, -1.0])
@pytest.mark.parametrize("v_kph", [10, 16, 21])
def test_no_command_toward_centre_just_before_it(side, v_kph):
  """The wheel spinning back at 300 deg/s: pushed on from far out, next to nothing from 0.1 s before the target on."""
  path = unwind(start=side * 150.0, rate=-side * 300.0, fade=15)
  new, old = both(v_kph, path)
  toward = [(-side * n[0], -side * o[0], side * ang) for n, o, (ang, _, _) in zip(new, old, path, strict=True)][25:]
  assert only_eased(new, old)
  assert any(o > 0.2 and n > 0.2 for n, o, a in toward if a > 45)
  assert any(o > 0.3 for _, o, a in toward if 0 < a < 29)
  assert all(n <= 0.25 * max(o, 0.0) + 1e-9 for n, o, a in toward if 0 < a < 29)   # the target's filtered rate still dies out here
  assert all(n <= 1e-9 for n, _, a in toward if 0 < a < 18)


def test_the_wheel_is_let_go_earlier():
  path = [(100.0, 0.0, -2.0)] * 100 + [(100.0, 0.0, -max(0.0, 2.0 - 0.02 * k)) for k in range(100)]
  new, old = both(20, path, plan=0.0)
  assert same(new[:100], old[:100]) and only_eased(new, old)
  assert any(o[0] > 0.1 and n[0] < 0.35 * o[0] for n, o in zip(new[100:], old[100:], strict=True))
  new, old = both(20, path, plan=300.0)   # the model's path goes on turning: a dip
  assert same(new[:130], old[:130])


def test_the_holding_command_stays_as_far_as_the_model_turns_on():
  for plan, eased_by in ((0.0, 0.7), (48.0, 0.7), (60.0, 0.35), (72.0, 0.0), (math.inf, 0.0)):   # of a target at 60 deg
    lc, _ = build(True, NAME)
    for k in range(60):   # 120 deg falling at 150 deg/s to 60, the wheel standing at 120
      out = left(lc, steer=1.0, ang=120.0, rate=0.0, des=120.0 - 60.0 * min(1.0, k / 40), plan=300.0 if k < 20 else plan * max(1.0, 2.0 - k / 40))
      if k == 40:
        assert 1.0 - out == pytest.approx(eased_by, abs=0.02)


def test_nothing_new_is_taken_off_without_a_whole_path():
  """The target through centre while the command still holds the wheel in the turn, the path lost at any moment of it."""
  for lost in range(0, 60, 5):
    lc, _ = build(True, NAME)
    was = 1.0
    for k in range(80):   # 60 deg falling through centre to -20 at 200 deg/s, the wheel standing at 60
      out = left(lc, steer=0.1, ang=60.0, rate=0.0, des=max(-20.0, 60.0 - 2.0 * k), plan=math.inf if k >= lost else 0.0)
      assert k < lost or out == pytest.approx(min(was + 0.7 / FREE, 1.0), abs=1e-9)   # only back, over FREE
      was = out
    assert was == 1.0


@pytest.mark.parametrize("path", [
  [(3.0 + k * 0.8, 80.0, -min(2.0, 0.2 + k * 0.02)) for k in range(150)],   # turning in
  [(90.0, 0.0, -1.5)] * 150,                                      # holding a turn
  [(1.0, 5.0, -0.02)] * 150,                                      # straight
])
def test_turning_in_holding_and_straight_are_the_same(path):
  new, old = both(20, path)
  assert same(new, old)


@pytest.mark.parametrize("kw", [{"v_kph": 30}, {"v_kph": 40}, {"v_kph": 80}, {"v_kph": 20, "on": False}, {"v_kph": 20, "pressed": True},
                                {"v_kph": 20, "active": False}])
def test_the_same_from_30_kph_switched_off_hands_on_or_inactive(kw):
  for path in (unwind(fade=15), wander(9)):
    new, old = both(path=path, **kw)
    assert same(new, old)


@pytest.mark.parametrize("side", [1.0, -1.0])
@pytest.mark.parametrize("v_kph, ang", [(20, 100.0), (20, 126.0), (18, 155.0), (17, 170.0)])   # short of the target, and at it
@pytest.mark.parametrize("n", [10, 20, 40])
@pytest.mark.parametrize("plan", [None, 0.0])
def test_a_dip_of_the_request_mid_turn(side, v_kph, ang, n, plan):
  """The target down and up again while the wheel stands in the turn: a tenth changes nothing, more leaves 30 % at least."""
  for dip in (0.1, 0.2, 0.3):
    new, old = both(v_kph, [(side * ang, 0.0, -side * 1.5 * (1 - dip * max(0.0, 1 - abs(k - 100) / n))) for k in range(200)], plan=plan)
    assert only_eased(new, old)
    assert same(new, old) if dip == 0.1 else all(abs(n[0]) >= 0.3 * abs(o[0]) - 1e-9 for n, o in zip(new, old, strict=True))


@pytest.mark.parametrize("before", ["on", "switch off", "driver"])
def test_an_earlier_larger_turn_does_not_count(before):
  """A larger left turn, straight on, a right turn, then a smaller left turn with a 5 % dip: nothing of the first is left."""
  def turn(ang, n):
    lat = ang / 170.0 * 1.5
    return [(ang, 0.0, -lat)] * n
  for first in ([*turn(300.0, 100), *turn(0.0, 150), *turn(-100.0, 100), *turn(0.0, 50)],   # through the other side
                [*turn(300.0, 100), *turn(60.0, 150)],                                       # without leaving the side,
                [*turn(270.0, 100), *[p for k in range(50) for p in turn(270.0 - 2.1 * k, 1)], *turn(165.1, 5)]):   # and hardly rising again
    path = first + [(170.0, 0.0, -1.5 * (1 - 0.05 * max(0.0, 1 - abs(k - 200) / 10))) for k in range(300)]
    kw = {"pressed": [before == "driver" and k < 100 for k in range(len(path))]}
    if before == "switch off":
      kw["values"] = [k >= 100 for k in range(len(path))]
    new, old = both(17, path, plan=0.0, **kw)
    assert only_eased(new, old) and same(new[-250:], old[-250:])


def test_turning_in_past_the_target_and_stopping_is_the_same():
  path = [(50.0 + 1.2 * k, 120.0, -1.0) for k in range(80)] + [(146.0, 0.0, -1.0 + 0.002 * k) for k in range(60)]
  new, old = both(18, path)
  assert same(new[:80], old[:80])
  assert only_eased(new, old) and all(abs(n[0]) >= 0.3 * abs(o[0]) - 1e-9 for n, o in zip(new, old, strict=True))


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_into_the_next_turn_the_other_way_nothing_is_taken_off(side):
  """The target on through centre at once with the wheel: the returning command is the one that turns into the next turn."""
  path = [(side * (100.0 - 2.0 * k), -side * 200.0, side * 1.5 * min(1.0, (k - 20) / 25)) for k in range(90)]
  new, old = both(18, path)
  assert only_eased(new, old) and same(new[5:], old[5:])


def test_a_dip_while_the_wheel_still_turns_in():
  for rate, least in ((30.0, 0.75), (40.0, 1.0)):
    path = [(100.0 + rate * (k - 100) * 0.01, rate, -1.5 * (1 - 0.2 * max(0.0, 1 - abs(k - 100) / 15))) for k in range(140)]
    new, old = both(18, path, plan=0.0)
    assert only_eased(new, old) and all(abs(n[0]) >= least * abs(o[0]) - 1e-9 for n, o in zip(new, old, strict=True))


@pytest.mark.parametrize("grab", range(100, 200, 7))
def test_the_command_comes_back_gradually_when_the_driver_takes_the_wheel(grab):
  path = [(100.0, 0.0, -2.0)] * 100 + [(100.0, 0.0, -max(0.6, 2.0 - 0.02 * k)) for k in range(150)]
  new, old = both(18, path, pressed=[k >= grab for k in range(250)], plan=0.0)
  assert only_eased(new, old) and same(new[grab + FREE:], old[grab + FREE:])


def test_the_saturation_check_sees_the_command_before_it(monkeypatch):
  seen = []
  monkeypatch.setattr(lt.LatControlTorque, "_check_saturation", lambda self, saturated, *a: seen.append(bool(saturated)) or False)
  both(37, [(35.0 - 0.99 * k, -99.0, 0.05) for k in range(-55, 30)])
  half = len(seen) // 2
  assert seen[:half] == seen[half:] and any(seen)


def test_nothing_of_it_is_left_afterwards():
  """Through a turn exit with it on, then the driver takes the wheel, the switch goes off: the plain command after FREE."""
  path = unwind(n=150, fade=15) * 3
  pressed = [150 <= k < 410 for k in range(len(path))]   # longer than the switch takes to be read and to fade
  values = [k < 200 for k in range(len(path))]
  new, old = both(20, path, pressed=pressed, values=values)
  assert only_eased(new, old) and not same(new[:150], old[:150]) and same(new[150 + FREE:], old[150 + FREE:])


def test_a_bad_request_frame_is_handled_as_before():
  path = unwind(fade=15)
  path[30] = (path[30][0], path[30][1], float("nan"))
  new, old = both(20, path)
  assert [math.isnan(n[0]) for n in new] == [math.isnan(o[0]) for o in old]
