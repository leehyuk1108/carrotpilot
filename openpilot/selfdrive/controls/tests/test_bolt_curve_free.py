"""Bolt EUV in a faster curve (2026-12-31, inside TurnExitDamp): the wheel stands turned further than asked until the command
has gone to nothing or past it, so from 45 km/h (none at 35, less from 90, none at 110) the command gathers torque out of the
turn for as long as that lasts. Only on the Bolt fingerprints, in a curve, with the switch on and the driver's hands off; let
go of when the wheel moves (12 deg/s or 1 m/s^2 per s, nothing new from half that), the request is met or the driver holds the
wheel in the turn, and nothing new while the request rises. The controller's own terms stay those without it."""
import itertools
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_bolt_turn_exit import BOLTS, NAME, wander
from openpilot.selfdrive.controls.tests.test_turn_exit_damp import build, have, logged, same

DT, OUT, IN, MAX, OTHER = lt.DT_CTRL, lt.CURVE_FREE_OUT, lt.CURVE_FREE_IN, lt.CURVE_FREE_MAX, lt.CURVE_FREE_OTHER_WAY
PAST = lt.CURVE_FREE_OUT_PAST
GONE = math.ceil(MAX / OUT / DT) + 1   # updates to let go of all of it


def at(x, k):
  return x[k] if isinstance(x, list) else x


def drive(v_kph, path, name=NAME, on=True, part=True, pressed=False, hand=0.0, values=None):
  """Per update (torque, pid_log.output, p + i + d + f, switch fade, target angle, gathered). path: (wheel deg, deg/s, desired
  lateral accel, right positive) per update; the model's path keeps the request of the moment. pressed, hand: one or a list."""
  from openpilot.cereal import car, log
  from opendbc.car.vehicle_model import VehicleModel
  lc, CP = build(on, name)
  if not part:
    lc.curve_free_part = lambda *_: 0.0
  VM, params, v, out = VehicleModel(CP.as_reader()), log.LiveParametersData.new_message(), v_kph / 3.6, []
  for k, (ang, rate, d) in enumerate(path):
    if values is not None:
      lc.params.values[lt.TURN_EXIT_DAMP_PARAM] = values[k]
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=ang, steeringRateDeg=rate, steeringPressed=at(pressed, k), steeringTorque=at(hand, k))
    model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[d] * 33))
    torque, des, p = lc.update(True, CS, VM, params, False, d / v ** 2, NS(angularVelocity=[], orientationNED=[]), False, model_data=model)
    out.append((torque, p.output, p.p + p.i + p.d + p.f, lc.turn_exit_share, des, lc.curve_free))
  return out


def both(v_kph, path, **kw):
  return drive(v_kph, path, **kw), drive(v_kph, path, part=False, **kw)


def accel(v_kph, deg, name=NAME):
  """The lateral accel (right positive) the controller measures for a wheel angle."""
  from opendbc.car.vehicle_model import VehicleModel
  v = v_kph / 3.6
  return -VehicleModel(build(True, name)[1].as_reader()).calc_curvature(math.radians(deg), v, 0.0) * v ** 2


def stuck(side=1.0, v_kph=57, deg=25.0, fall=1.2, after=200, hold=100):
  """The wheel at deg to one side all along; the request that angle's accel for hold updates, then fall m/s^2 less over 2 s."""
  a = accel(v_kph, side * deg)
  return [(side * deg, 0.0, a - math.copysign(fall * float(np.clip((k - hold) / 200, 0.0, 1.0)), a)) for k in range(hold + 200 + after)]


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_a_wheel_that_stands_too_far_gets_let_out(side):
  new, old = both(57, stuck(side))
  assert all(n[5] == 0.0 for n in new[:100]) and same(new[:100], old[:100])   # nothing while the request is met
  got = [-side * n[5] for n in new]
  assert min(got) >= 0.0 and MAX * 0.95 < max(got) <= MAX and got[100 + 100] > 0.25   # 1 s into the fall already
  first = [next((k for k, o in enumerate(out) if side * o[0] <= 0.0), len(out)) for out in (new, old)]
  assert first[0] + 70 < first[1]   # the command is through nothing over 0.7 s sooner
  assert all(side * n[0] >= min(side * o[0], -OTHER) - 1e-9 for n, o in zip(new, old, strict=True))
  assert all(abs(b[5] - a[5]) <= IN * DT + 1e-9 for a, b in itertools.pairwise(new))
  assert [n[2] for n in new] == [o[2] for o in old] and all(logged(n) for n in new)   # not in the PID


def test_let_go_when_the_wheel_comes_back_or_the_request_is_met():
  path = stuck(after=100)
  a = path[-1][2]
  back = path + [(25.0 - 0.3 * k, -30.0, a) for k in range(30)]
  got = [abs(n[5]) for n in drive(57, back)]
  assert got[len(path) - 1] > 0.35 and got[len(path) + GONE - 1] == 0.0
  met = path + [(25.0, 0.0, accel(57, 25.0))] * 60
  assert abs(drive(57, met)[len(path) + GONE + 5][5]) == 0.0


def gathered(side=1.0):
  """The path to a wheel that is being let out, all of it gathered, and the last request."""
  path = stuck(side)[:215]
  return path, path[-1][2]


@pytest.mark.parametrize("side", [1.0, -1.0])
@pytest.mark.parametrize("hand, left", [(0.25, 1.0), (0.35, 0.55), (0.4, 0.3), (0.46, 0.0), (0.5, 0.0), (0.55, 0.0), (1.1, 0.0)])
def test_a_light_hand_in_the_turn_is_not_fought(side, hand, left):
  """Short of steeringPressed (1 Nm) as well: what is there goes within 0.2 s, not only nothing new."""
  path, d = gathered(side)
  hands = [0.0] * len(path) + [side * hand] * 200
  got = [abs(n[5]) for n in drive(57, path + [(side * 25.0, 0.0, d)] * 200, hand=hands)]
  assert got[len(path) - 1] > 0.6
  assert max(got[len(path) + GONE:]) <= left * MAX + 1e-9


@pytest.mark.parametrize("rate", [6.0, 8.0, 10.0, 12.0, 15.0])
def test_a_wheel_coming_back_slowly(rate):
  path, d = gathered()
  back = path + [(25.0 - rate * DT * (k + 1), -rate, d) for k in range(60)]
  got = [abs(n[5]) for n in drive(57, back)][len(path) - 1:]
  assert got[0] > 0.6 and all(b <= a + 1e-9 for a, b in itertools.pairwise(got))   # never more on a wheel that moves
  assert rate < 12.0 or got[GONE] == 0.0


@pytest.mark.parametrize("up", [0.2, 0.3, 0.6])
def test_nothing_new_while_the_request_rises(up):
  path = stuck(fall=0.9, after=0)[:260]
  rises = [(25.0, 0.0, path[-1][2] - up * DT * k) for k in range(200)]   # more to the left again
  got = [abs(n[5]) for n in drive(57, path + rises)]
  assert got[len(path) - 1] > 0.1
  after = got[len(path) + 40:]   # the request's rate is filtered
  assert all(b <= a + 1e-9 for a, b in itertools.pairwise(after)) and (up < 0.6 or after[-1] < 0.5 * after[0])


def test_a_request_that_is_met_while_both_go_down():
  assert lt.curve_free_step(25.0, -1.5, 5.0, -1.5, 0.0, 0.0)[1] == 0.0   # whatever it does next
  assert lt.curve_free_step(25.0, -1.45, 5.0, -1.5, 0.0, 0.0)[1] > 0.0


@pytest.mark.parametrize("v_kph, deg, rate", [(57, 10.0, 6.0), (57, 10.0, 20.0), (57, 10.0, 60.0), (90, 3.0, 3.0), (90, 3.0, 5.0)])
def test_not_while_the_wheel_still_turns_in(v_kph, deg, rate):
  """At 90 km/h 3 deg/s of the wheel turn the car as fast as 7 deg/s at 57."""
  path = [(deg, 0.0, accel(v_kph, deg))] * 50
  path += [(deg + rate * DT * k, rate, 0.75 * accel(v_kph, deg + rate * DT * k)) for k in range(int(deg * 2 / rate / DT) + 1)]
  assert max(abs(n[5]) for n in drive(v_kph, path)) < 0.02   # what the filter lets through


@pytest.mark.parametrize("v_kph", [60, 90])
@pytest.mark.parametrize("late", [0.2, 0.35])
@pytest.mark.parametrize("secs", [3.2, 4.0, 4.8, 5.6])
def test_a_lane_change_with_a_late_wheel(v_kph, late, secs):
  """3.5 m to the side, the wheel as asked but late, in the steps of the car's signals. It stands past a falling request
  there for a moment, too, and gets some of it."""
  w, top = 2 * math.pi / secs, 2 * math.pi * 3.5 / secs ** 2
  deg = top / abs(accel(v_kph, 1.0))
  path = []
  for k in range(int((secs + 1.0) / DT)):
    asked, ang = (deg * math.sin(w * t) if 0.0 < t < secs else 0.0 for t in (k * DT, k * DT - late))
    rate = deg * w * math.cos(w * (k * DT - late)) if 0.0 < k * DT - late < secs else 0.0
    path.append((round(ang * 16) / 16, float(round(rate)), accel(v_kph, asked)))
  assert max(abs(n[5]) for n in drive(v_kph, path)) < (0.15 if late < 0.3 else 0.28)


def test_a_hand_that_trembles_does_not_shake_the_command():
  path = stuck()[:272]
  n = 400
  hands = [0.0] * len(path) + [round(0.4 + 0.01 * math.sin(2 * math.pi * 2.0 * k * DT), 2) for k in range(n)]
  still = [0.0] * len(path) + [0.41] * n
  got, ref = ([x[0] for x in drive(57, path + [path[-1]] * n, hand=h)][-200:] for h in (hands, still))
  assert max(abs(g - r) for g, r in zip(got, ref, strict=True)) < 0.03


def test_letting_go_of_the_wheel_starts_over():
  path, d = gathered()
  held = path + [(25.0, 0.0, d)] * 100
  got = [abs(n[5]) for n in drive(57, held, hand=[1.1 if 0 <= k - len(path) < 40 else 0.0 for k in range(len(held))],
                                 pressed=[0 <= k - len(path) < 40 for k in range(len(held))])][len(path) + 40:]
  assert got[0] == 0.0 and got[10] < 0.03 and got[20] < 0.1


def test_a_wheel_has_to_stand_first():
  a, moving = accel(57, 25.0), 15.0
  path = [(25.0 + (1 if k % 40 < 20 else -1) * 0.1, moving * (1 if k % 40 < 20 else -1), a + 0.8) for k in range(120)]
  still = [(25.0, 0.0, a + 0.8)] * 60
  got = [abs(n[5]) for n in drive(57, path + still)]
  assert max(got[:120]) == 0.0 and got[125] < 0.01 < got[179]
  path = [(25.0, 0.0, a)] * 60 + [(25.0, 20.0, a)] * 5 + [(25.0, 0.0, a + 0.8)] * 60   # and again after a jump
  got = [abs(n[5]) for n in drive(57, path)]
  assert got[70] < 0.01 < got[124]


def test_nothing_new_once_switched_off():
  path = [(25.0, 0.0, accel(57, 25.0))] * 200
  path += [(25.0, 0.0, path[0][2] + min(2.0 * DT * k, 1.6)) for k in range(200)]
  values = [k < 195 for k in range(len(path))]
  assert max(abs(n[5]) for n in drive(57, path)) > 0.35
  off = drive(57, path, values=values)
  read = next(k for k, n in enumerate(off) if n[3] < 1.0)
  assert max(abs(n[5]) for n in off[read:]) <= abs(off[read - 1][5]) + 1e-9


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_nothing_left_past_centre(side):
  path, d = gathered(side)
  back = path + [(side * (25.0 - 3.0 * k), side * -300.0, d) for k in range(1, 25)]
  out = drive(57, back)[len(path):]
  assert abs(out[2][5]) > 0.3
  past = [abs(n[5]) for n, (ang, _, _) in zip(out, back[len(path):], strict=True) if side * ang < 0.0]
  assert past[0] > 0.0 and past[4] == 0.0 and all(a - b <= PAST * DT + 1e-9 for a, b in itertools.pairwise(past))   # soon, no step


def test_a_request_on_its_way_up_again_counts_ahead():
  def rate(up):
    return lt.curve_free_step(16.0, -1.6, -up, -2.0, 0.0, 0.0)   # 0.4 m/s^2 too far to the left
  assert rate(0.0)[0] > 0.0 and rate(0.0)[1] == pytest.approx(MAX * 0.6)
  assert rate(0.8) == (-OUT, 0.0) and rate(0.55)[0] == pytest.approx(0.0, abs=1e-9)
  assert 0.0 < rate(0.075)[0] < 0.5 * rate(0.0)[0] and rate(0.15)[0] == 0.0   # nothing new on one that rises
  assert rate(-0.1)[0] > rate(0.0)[0] and rate(-0.3) == rate(-5.0)   # one on its way down as well, up to LEAD_MAX


@pytest.mark.parametrize("name", BOLTS + ["CHEVROLET_TRAVERSE", "CHEVROLET_MALIBU_ASCM", "CHEVROLET_TRAILBLAZER", "CHEVROLET_VOLT"])
def test_only_on_the_bolts_with_the_switch_on(name):
  have(name)
  new, old = both(57, stuck(), name=name)
  assert same(new, old) == (name not in BOLTS)
  assert same(*both(57, stuck(), name=name, on=False))


@pytest.mark.parametrize("v_kph, deg, there", [(30, 60.0, False), (34.9, 45.0, False), (46, 30.0, True), (88, 12.0, True), (111, 9.0, False),
                                               (57, 5.0, False), (90, 2.0, False)])
def test_only_at_speed_and_in_a_curve(v_kph, deg, there):
  new = drive(v_kph, stuck(v_kph=v_kph, deg=deg, fall=min(1.2, 0.9 * abs(accel(v_kph, deg)))))
  assert (max(abs(n[5]) for n in new) > 0.3) == there and (there or all(n[5] == 0.0 for n in new))


def test_gone_with_the_speed_and_straightening_out():
  full = (-1.0, 0.0, -2.0, 0.0, 0.0)
  assert lt.curve_free_step(16.0, *full) == (IN, MAX)
  assert lt.curve_free_step(35 / 3.6, *full)[1] == 0.0 and lt.curve_free_step(110 / 3.6, *full)[1] == 0.0
  assert lt.curve_free_step(16.0, 0.5, 0.0, -0.5, 0.0, 0.0)[1] == 0.0


def test_the_driver():
  path = stuck(after=300)
  n = len(path)
  pressed = [320 <= k < 400 for k in range(n)]
  new, old = both(57, path, pressed=pressed)
  got = [abs(x[5]) for x in new]
  assert got[319] > 0.35 and got[320 + GONE:400] == [0.0] * (80 - GONE) and got[-1] > 0.35
  assert max(abs(x[5]) for x in drive(57, path, hand=0.46)) == 0.0   # holding the wheel in the turn, left positive
  assert max(abs(x[5]) for x in drive(57, path, hand=-0.5)) > 0.35   # helping it out
  let_go = [abs(x[5]) for x in drive(57, path, hand=[0.6 if k >= 320 else 0.0 for k in range(n)])]
  assert let_go[319] > 0.35 and let_go[320 + GONE] == 0.0


def test_switching_it_off_fades():
  path = stuck(after=600)
  off = [k < 400 for k in range(len(path))]
  new = [abs(n[5]) for n in drive(57, path, values=off)]
  assert new[399] > 0.35 and new[-1] == 0.0
  assert max(a - b for a, b in itertools.pairwise(new)) <= OUT * DT + 1e-9


@pytest.mark.parametrize("v_kph", [42, 60, 85])
@pytest.mark.parametrize("seed", range(4))
def test_anything_goes(v_kph, seed):
  """Any wheel and request, with the driver's hands on and off: bounded, never faster than it is let go of past centre, and never more than
  OTHER_WAY against the turn unless the controller itself is there."""
  path = [(a * 0.3, r * 0.3, d) for a, r, d in wander(seed)]
  new, old = both(v_kph, path, pressed=[200 <= k < 260 for k in range(len(path))])
  for n, o in zip(new, old, strict=True):
    side = math.copysign(1.0, n[5])
    assert abs(n[5]) <= MAX and side * n[0] <= max(side * o[0], OTHER) + 1e-6
    assert n[2] == o[2] and logged(n) and math.isfinite(n[0])
  assert all(abs(b[5] - a[5]) <= PAST * DT + abs(p[0] - q[0]) + 1e-9 for a, b, p, q in zip(new, new[1:], old, old[1:], strict=False))


@pytest.mark.parametrize("k", range(6))
def test_bad_values_let_go(k):
  x = [16.0, -1.0, 0.0, -2.0, 0.0, 0.0]
  assert lt.curve_free_step(*x)[0] > 0.0
  x[k] = math.nan
  assert lt.curve_free_step(*x) == (-OUT, 0.0)


def test_a_bad_signal_is_gone_with_it():
  path = stuck()[:215] + [stuck()[214]] * 100
  for bad in ({"hand": [math.nan if k == 215 else 0.0 for k in range(len(path))]}, {}):
    use = [(a, math.nan if k == 215 and not bad else r, d) for k, (a, r, d) in enumerate(path)]
    got = [abs(n[5]) for n in drive(57, use, **bad)]
    assert got[214] > got[215] >= got[214] - OUT * DT - 1e-9 and got[-1] > 0.35 and all(map(math.isfinite, got))


def test_left_and_right_are_the_same():
  rng = np.random.default_rng(1)
  for v, d, r, a, w, h in rng.uniform([5, -3, -3, -3, -40, -1], [35, 3, 3, 3, 40, 1], (500, 6)):
    assert lt.curve_free_step(v, d, r, a, abs(w) / 10, h) == pytest.approx(lt.curve_free_step(v, -d, -r, -a, abs(w) / 10, h))
