"""Traverse slow turns (2026-12-27): below 17 km/h a wheel short of the target gets the torque left over (it stood at
~120 deg for 2 s with 177 asked, at 0.75 of the torque), and one far past it is no longer held there. Only toward the target,
in over time and out at once; the torque that holds the wheel in the turn never turns round. The stock command exactly
close to the target, for a wheel on its way there, for gentle requests, from 17.3 km/h, with the driver's hands on, after
the turn and on every other car. The controller runs with the settings of the car it was made for."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_traverse_error_blend import make

TRAVERSE = "CHEVROLET_TRAVERSE"
SETTINGS = {"LateralTorqueCustom": 1, "LateralTorqueKpV": 160, "LateralTorqueKiV": 50, "LateralTorqueKf": 100,
            "LateralTorqueKd": 0, "LateralTorqueAccelFactor": 2000, "LateralTorqueFriction": 0, "SteerActuatorDelay": 30,
            "LatTorqueLimitPFilter": 0, "TraverseCurveSmooth": True, "TraverseLowSpeedSmooth": True, "TurnExitDamp": True}
STEER_RATIO = 17.2   # CustomSR 172


class Settings:
  """lc.params stand-in: SETTINGS, the rest as stored; no writes."""
  def __init__(self, real, values):
    self.real, self.values = real, values

  def get(self, key, *a, **k):
    return self.values[key] if key in self.values else self.real.get(key, *a, **k)

  def get_bool(self, key, *a, **k):
    return bool(self.values[key]) if key in self.values else self.real.get_bool(key, *a, **k)

  def get_int(self, key, *a, **k):
    return int(self.values[key]) if key in self.values else self.real.get_int(key, *a, **k)

  def get_float(self, key, *a, **k):
    return float(self.values[key]) if key in self.values else self.real.get_float(key, *a, **k)


class Rig:
  """One controller: update() with the target and the wheel as angles (deg, left positive) at a speed. Its command and
  its integrator, both left positive."""
  def __init__(self, push=True, name=TRAVERSE, **settings):
    from openpilot.cereal import log
    from opendbc.car.vehicle_model import VehicleModel
    saved = lt.NNFF_LOW_SPEED_PUSH_CARS
    lt.NNFF_LOW_SPEED_PUSH_CARS = saved if push else ()
    try:
      self.lc, CP, CI = make(name, True, 2)   # ChevroletSteerFF 2: the Volt model, as FrogPilot
    finally:
      lt.NNFF_LOW_SPEED_PUSH_CARS = saved
    if not CI.use_nnff:
      pytest.skip(f"no NNFF model for {name} in this build")
    self.lc.params = Settings(self.lc.params, {**SETTINGS, **settings})
    self.VM = VehicleModel(CP.as_reader())
    self.VM.update_params(1.0, STEER_RATIO)
    self.params = log.LiveParametersData.new_message()
    for _ in range(300):    # the settings are read and the switches faded in
      self(60, 0, 0, active=False)
    self.lc.frame = 0

  def __call__(self, v_kph, target, wheel, rate=0.0, pressed=False, active=True, limited=False, hand=0.0):
    from openpilot.cereal import car
    v = v_kph / 3.6
    curvature = -self.VM.calc_curvature(math.radians(target), v, 0.0)
    model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[curvature * v ** 2] * 33))
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=wheel, steeringRateDeg=rate, steeringPressed=pressed, steeringTorque=hand)
    self.torque, _, pid_log = self.lc.update(active, CS, self.VM, self.params, limited, curvature,
                                             NS(angularVelocity=[], orientationNED=[]), False, model_data=model)
    assert pid_log.output == pytest.approx(self.torque, rel=1e-6, abs=1e-7, nan_ok=True)
    return self.torque


def pair(**settings):
  return Rig(True, **settings), Rig(False, **settings)


@pytest.fixture
def push_alone(monkeypatch):
  """Without the torque gathered for a wheel that stays short, which has its own tests at the end."""
  monkeypatch.setattr(lt, "LOW_SPEED_HOLD_MAX", 0.0)


def held(*a, n=60, **k):
  """The command after n updates of the same frame: with the push and without it."""
  out = []
  for rig in pair():
    for _ in range(n):
      last = rig(*a, **k)
    out.append(last)
  return out


@pytest.mark.parametrize("v_kph, setpoint, measurement, expect", [
  (15, 5.0, 3.75, 1.0), (15, -5.0, -3.75, 1.0),    # 25% short, either side
  (15, 5.0, 0.0, 1.0), (15, 5.0, -2.0, 1.0),       # further short, wheel still on the other side
  (15, 5.0, 4.25, 0.5),                            # 15% short: halfway
  (15, 5.0, 4.75, 0.0), (15, 5.0, 5.0, 0.0),       # 5% short, there
  (15, 5.0, 6.0, 0.0), (15, -5.0, -9.0, 0.0),      # past the target
  (15, 1.2, 0.0, 1.0), (15, 1.05, 0.0, 0.5), (15, 0.9, 0.0, 0.0), (15, 0.0, 0.5, 0.0),   # gentle requests
  (15.8, 5.0, 0.0, 1.0), (16.56, 5.0, 0.0, 0.5), (17.3, 5.0, 0.0, 0.0), (80, 5.0, 0.0, 0.0),
  (15, math.nan, 1.0, 0.0), (15, 5.0, math.nan, 0.0), (15, math.inf, 1.0, 0.0),
])
def test_the_share(v_kph, setpoint, measurement, expect):
  assert lt.low_speed_push(v_kph / 3.6, setpoint, measurement) == pytest.approx(expect, abs=1e-9)


@pytest.mark.parametrize("s", [1, -1])
@pytest.mark.parametrize("setpoint, measurement, target_rate, wheel_rate, expect", [
  (5.0, 3.0, 0.0, 0.0, (5.0, 3.0)),
  (5.0, 3.0, 0.0, 2.0, (5.0, 3.7)),       # on its way: where it will be
  (5.0, 5.5, 0.0, -8.0, (5.0, 5.5)),      # past the target and coming back: where it is
  (5.0, 3.0, 4.0, 0.0, (5.0, 3.0)),       # a rising request: as it is
  (5.0, 3.0, -4.0, 0.0, (3.6, 3.0)),      # a falling one: what it will be
  (5.0, 3.0, -40.0, 0.0, (0.0, 3.0)),     # never through zero
])
def test_the_look_ahead_only_ever_leaves_less(s, setpoint, measurement, target_rate, wheel_rate, expect):
  got = lt.low_speed_ahead(s * setpoint, s * measurement, s * target_rate, s * wheel_rate)
  assert got == pytest.approx((s * expect[0], s * expect[1]))


@pytest.mark.parametrize("s", [1, -1])
@pytest.mark.parametrize("target_rate, wheel_rate, lasting, wheel", [
  (0.4, 0.4, 0.4, 3.0),       # as fast as the request keeps rising: no nearer
  (0.4, 0.2, 0.4, 3.0),       # slower: where it is, never further back
  (0.4, 1.4, 0.4, 3.35),      # faster: what it gains
  (0.4, 1.0, 0.2, 3.28),      # the request has only just started rising
  (0.2, 1.0, 0.4, 3.28),      # or stops
  (2.0, 2.45, 2.0, 3.7),      # a fast one: 0.45 of it at most, the wheel turns already
  (0.0, 2.0, 0.4, 3.7), (-1.0, 2.0, 0.4, 3.7), (0.4, 2.0, -1.0, 3.7), (0.4, 2.0, 0.0, 3.7),   # the wheel's own way
  (0.4, -2.0, 0.4, 3.0),      # one turning back
])
def test_a_wheel_gains_only_on_what_the_request_does_not(s, target_rate, wheel_rate, lasting, wheel):
  got = lt.low_speed_ahead(s * 5.0, s * 3.0, s * target_rate, s * wheel_rate, s * lasting)
  assert got == pytest.approx((s * min(5.0, 5.0 + target_rate * 0.35), s * wheel))


@pytest.mark.parametrize("s", [1, -1])
@pytest.mark.parametrize("setpoint, measurement, target_rate, wheel_rate, expect", [
  (3.0, 5.0, 0.0, 0.0, (3.0, 5.0)),
  (3.0, 5.0, 0.0, -2.0, (3.0, 4.3)),      # on its way back: where it will be
  (3.0, 5.0, 0.0, -20.0, (3.0, 0.0)),     # never through zero
  (3.0, 5.0, 0.0, 2.0, (3.0, 5.0)),       # still turning in: where it is
  (3.0, 5.0, -4.0, 0.0, (1.6, 5.0)),      # the request, falling or rising: what it will be
  (3.0, 5.0, 4.0, 0.0, (4.4, 5.0)),
  (-1.0, 5.0, 0.0, 0.0, (-1.0, 5.0)),     # the other way already
])
def test_the_look_ahead_past_the_target(s, setpoint, measurement, target_rate, wheel_rate, expect):
  got = lt.low_speed_past(s * setpoint, s * measurement, s * target_rate, s * wheel_rate)
  assert got == pytest.approx((s * expect[0], s * expect[1]))


@pytest.mark.parametrize("rates", [(math.nan, 0.0), (0.0, math.nan), (math.inf, 0.0), (0.0, -math.inf)])
def test_nothing_without_the_rates(rates):
  assert lt.low_speed_push(4.0, *lt.low_speed_ahead(5.0, 1.0, *rates)) == 0.0
  assert lt.low_speed_push(4.0, *lt.low_speed_ahead(5.0, 1.0, 0.0, 0.0, max(rates, key=lambda x: not math.isfinite(x)))) == 0.0
  assert lt.low_speed_push(4.0, *reversed(lt.low_speed_past(1.0, 5.0, *rates))) == 0.0


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("v_kph, target, wheel", [(15, 177, 122), (15, 150, 75), (12, 200, 120), (11, 83, 45)])
def test_a_wheel_standing_short_of_the_target_gets_the_torque_left_over(side, v_kph, target, wheel):
  on, off = held(v_kph, side * target, side * wheel, n=100)
  assert side * off < 0.97          # what stood still on the road
  assert side * on > 0.99           # all of it now


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("v_kph, target, wheel", [(11, 45, 32), (12.5, 47, 30), (14, 50, 37), (15, 55, 40)])
def test_a_wheel_standing_short_in_a_gentle_turn(side, v_kph, target, wheel, push_alone):
  """364, 2026-12-28: 40-55 deg asked, the wheel standing 13-17 short at 1.7 Nm, +0.04-0.08 of it from the push. Now enough
  more to turn it (it takes ~2 Nm there) and not yet all of the command."""
  on, off = held(v_kph, side * target, side * wheel, n=100)
  assert side * (on - off) * 2.957 > 0.4
  assert side * on < 1.0


@pytest.mark.parametrize("side", [1, -1])
def test_a_request_rising_with_the_wheel_is_not_caught_up_with(side):
  """The wheel follows 15 deg behind at 12 deg/s, the request rising as fast: pushed like a standing one. With the request
  steady it will be nearer: less."""
  def more(rise):
    on, off = pair()
    for k in range(-150, 1):   # ends at 60 asked, 45 there
      a, b = (r(13, side * (60 + rise * k / 100), side * (45 + 12 * k / 100), side * 12) for r in (on, off))
    return side * (a - b)
  assert more(12) > more(0) + 0.03


def test_the_rise_before_steering_was_off_is_forgotten():
  rig = Rig()
  for k in range(100):
    rig(13, 30 + 0.3 * k, 20)
  assert abs(rig.lc.desired_curvature_climb) > 0.0
  rig(13, 60, 20, active=False)
  assert rig.lc.desired_curvature_climb == 0.0


@pytest.mark.parametrize("side", [1, -1])
def test_the_error_is_taken_where_the_wheel_will_be(side):
  """At 60 deg/s toward the target the push works on the error 0.35 s on: that of a wheel standing 21 deg further."""
  errors = []
  for wheel, rate in ((90, 60), (111, 0)):
    rig, calls = Rig(True), []
    nn = rig.lc.torque_from_nn
    rig.lc.torque_from_nn = lambda x, nn=nn, calls=calls: calls.append(list(x)) or nn(x)
    rig(15, side * 177, side * wheel, side * rate)
    # speed, error, jerk, roll: the error's own response; the push's comes after the stock blend's
    errors.append([x[1] for x in calls if len(x) == 4][-1])
  assert errors[0] == pytest.approx(errors[1], rel=1e-4) and abs(errors[0]) > 1.0


@pytest.mark.filterwarnings("ignore:overflow encountered in exp")   # the stock response to the wheel far on the other side
def test_only_ever_toward_the_target_and_nothing_in_the_integrator():
  """Short of the target: more toward it. Past it: less of what holds the wheel there, never the other way round."""
  on, off = pair()
  pushed = eased = 0
  for v_kph in (10.5, 13, 15, 17, 22):
    for target in (-200, -90, -40, 40, 90, 200):
      for r in (on, off):
        r(v_kph, target, target, active=False)   # a new request, not a falling one
      for share in (-0.5, 0.0, 0.4, 0.8, 0.94, 1.0, 1.3):
        for rate in (-200, 0, 200):
          for _ in range(3):
            a, b = (r(v_kph, target, share * target, rate) for r in (on, off))
            side = math.copysign(1, target)
            more = side * (a - b)
            where = (v_kph, target, share, rate)
            if share < 1.0:
              assert more >= -1e-9, where
            else:
              assert more <= 1e-9, where
              assert more == 0.0 or rate or 0.0 <= side * a < side * b, where   # with a rate the damping comes on top
            pushed, eased = pushed + (more > 0.0), eased + (more < 0.0)
            assert on.lc.pid.i == off.lc.pid.i
  assert pushed > 50 and eased > 20


# the request, the wheel and its rate (2026-12-27 review: +100/+110 at -200 deg/s once got the full command to the left,
# and 356--8 at 14.1 km/h turned from +0.03 to -0.27)
@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("v_kph, target, wheel, rate, pressed", [
  (15, 150, 150, 0, False), (15, 150, 143, 0, False), (15, 150, 157, 0, False),       # there, or as good as
  (15, 150, 187, 0, False),                          # past it by a fifth of the wheel
  (15, 100, 110, -200, False), (15, 100, 100, -160, False), (10.01, 100, 100, -160, False), (14.12, 74.23, 80.91, -97, False),
  (15, 100, 150, -160, False),                       # past it and there within 0.35 s
  (15, 150, 100, 140, False),                        # short of it, the same
  (15, 150, 100, -40, False), (14.72, 79.63, 66.21, -85, False),   # short, but turning back (316, the hands just off)
  (15, 25, 5, 0, False), (15, 5, 25, 0, False), (10.03, 25, 10, 0, False),   # gentle requests, nearly straight
  (17.3, 177, 100, 0, False), (17.3, 100, 177, 0, False), (35, 100, 40, 0, False), (60, 30, 5, 0, False),   # faster
  (15, 177, 100, 0, True), (15, 100, 177, 0, True),  # the driver steers
  (15, 150, 100, math.nan, False), (15, 100, 150, math.nan, False),
])
def test_the_stock_command_otherwise(side, v_kph, target, wheel, rate, pressed):
  on, off = held(v_kph, side * target, side * wheel, side * rate, pressed)
  assert on == off or (math.isnan(on) and math.isnan(off))


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("v_kph, target, wheel", [(15, 130, 182), (15, 177, 248), (15.8, 177, 248)])
def test_a_wheel_past_the_target_is_let_go(side, v_kph, target, wheel):
  """The stock command holds it there; now it falls to nothing, not beyond, at most at 2 of the full command per second."""
  on, off = pair()
  a = []
  for _ in range(60):
    a.append(side * on(v_kph, side * target, side * wheel))
    last = side * off(v_kph, side * target, side * wheel)
  assert last > 0.1
  assert a[-1] < 0.1 * last and min(a) >= 0.0
  assert -np.diff(a).min() <= lt.LOW_SPEED_EASE_IN * 0.01 + 1e-6


@pytest.mark.parametrize("v_kph, target, wheel, stock", [
  (15, 130, 182, 1),                         # held there: down to nothing
  (12, 60, 75, -1), (11, 40, 200, -1), (15, -90, 90, -1)])   # the stock command turns it back already: nothing on top
def test_never_the_other_way(v_kph, target, wheel, stock):
  on, off = held(v_kph, target, wheel, n=100)
  assert off * stock > 0.05
  assert on == (pytest.approx(0.0, abs=1e-6) if stock > 0 else off)


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("rate, share", [(5, 1.0), (10, 1.0), (25, 0.5), (39, 1 / 30), (40, 0.0)])
def test_less_against_a_wheel_turning_back(side, rate, share, push_alone):
  """Also of what is left under the limit: at 15 km/h with 150 asked the push takes the whole command up to it."""
  full, part = (held(15, side * 150, side * 100, side * -r, n=100) for r in (0.0, rate))
  assert side * full[0] == pytest.approx(1.0)
  assert side * (part[0] - part[1]) == pytest.approx(share * (1.0 - side * part[1]), abs=1e-6)


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("gain", [6, 0, -6])
def test_a_falling_request_whatever_the_speed_does(side, gain):
  """150 deg falling at 80 deg/s with the wheel 30 short: in 0.35 s it is past the target, so nothing more, rather less
  of what holds it (the request's rate is a 0.1 s low-pass). The rate is that of the request, not of its lateral accel,
  which rises here at 6 km/h per second."""
  on, off = pair()
  for r in (on, off):
    for _ in range(100):
      r(11, side * 150, side * 150)
  most = 0.0
  for k in range(1, 60):
    t = k / 100
    a, b = (r(11 + gain * t, side * (150 - 80 * t), side * (120 - 26 * t), side * -5) for r in (on, off))
    if t >= 0.2:
      assert 0.0 <= side * a <= side * b, t
      most = max(most, side * (b - a))
  assert most > 0.1


@pytest.mark.parametrize("side", [1, -1])
def test_the_wheel_is_not_let_go_for_a_request_that_falls_a_little(side):
  """200 deg asked, falling by 60 deg/s with the wheel 10 short (as 317 did, where 0.97 fell to 0.46 and came back
  within 0.4 s, 2026-12-27 review): the stock command."""
  on, off = pair()
  for r in (on, off):
    for _ in range(100):
      r(13, side * 200, side * 200)
  for k in range(1, 60):
    target = 200 - 0.6 * k
    a, b = (r(13, side * target, side * (target - 10), side * -60) for r in (on, off))
    assert a == b, k


@pytest.mark.parametrize("side", [1, -1])
def test_the_damping_counts_for_not_the_other_way(side):
  """A wheel rushing past the target at 150 deg/s: the stock command, the damping in it, still holds it a little. That is
  all there is to take off."""
  on, off = pair()
  for r in (on, off):
    for _ in range(100):
      r(15, side * 177, side * 177)
    for k in range(40):
      r.last = r(15, side * 177, side * (195 + 1.5 * k), side * 150)
      r.held = side * r.last
  assert off.held > 0.02
  assert -1e-6 <= on.held < 0.5 * off.held


@pytest.mark.parametrize("wheel, target, expect", [
  (1.0, 0.0, 0.0), (1.2, 0.0, 0.2), (1.5, 0.0, 0.5), (2.0, 0.0, 1.0),   # more wheel than the push asks for (0.9 to 1.2)
  (-1.2, 0.0, 0.2), (3.0, 2.4, 0.0), (3.0, 2.1, 0.5), (3.0, 1.8, 1.0),   # 20, 30 and 40% past
])
def test_the_share_taken_off_past_the_target(wheel, target, expect):
  assert lt.low_speed_push(4.0, wheel, target, lt.LOW_SPEED_EASE_PAST_BP, lt.LOW_SPEED_EASE_WHEEL_BP) == pytest.approx(expect, abs=1e-9)


def test_the_controller_asks_for_the_two_with_their_own_thresholds(monkeypatch):
  calls, push = [], lt.low_speed_push
  monkeypatch.setattr(lt, "low_speed_push", lambda *a: calls.append(a[3:]) or push(*a))
  Rig(True)(13, 20, 45)
  assert calls[-2:] == [(), (lt.LOW_SPEED_EASE_PAST_BP, lt.LOW_SPEED_EASE_WHEEL_BP)]


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("target, already", [(174, False), (155, True)])
def test_the_damping_of_a_wheel_flying_back_stays(target, already, side):
  """316 on its way out of a turn: the wheel far past the target, coming back at 192 deg/s. The PID's hold is taken off,
  the damping's 0.138 is not; and with the PID turning it back already, nothing is."""
  on, off = pair()
  for r in (on, off):
    for _ in range(100):
      r(12.7, side * 204, side * 204)
    for k in range(30):
      r.last = side * r(12.7, side * (target - k), side * (262 - 1.92 * k), side * -192)
  assert (0.02 < off.last < 0.138) if already else off.last > 0.15
  assert on.last == pytest.approx(min(off.last, 0.138), abs=1e-6)


def test_the_request_before_steering_was_off_is_forgotten(push_alone):
  """150 deg asked, steering off, 100 asked: no falling request, so the wheel standing at 50 is pushed at once."""
  on, off = pair()
  for r in (on, off):
    for _ in range(50):
      r(14, 150, 150)
    r(14, 150, 150, active=False)
    r.last = r(14, 100, 50)
  assert on.last - off.last == pytest.approx(lt.LOW_SPEED_PUSH_IN * 0.01, rel=1e-3)


@pytest.mark.parametrize("gain", [6, 0, -6])
def test_a_steady_request_whatever_the_speed_does(gain):
  """130 deg asked and the wheel standing at 95: pushed, also while slowing down (its lateral accel falls)."""
  on, off = pair()
  for r in (on, off):
    for k in range(60):
      last = r((14, 12)[gain > 0] + gain * k / 100, 130, 95)
    r.last = last
  assert on.last > min(off.last + 0.1, 0.999)


def limits(last, torque, hand=0.0):
  """The GM port's: 20 up and 25 down per 3 updates (CustomSteerDeltaUp/Down on the car), of 300; less against a driver of more than
  0.65 Nm (left positive), 4 per 0.01 Nm."""
  up, down = 20, 25
  lo = max(last - down, -up) if last > 0 else last - up
  hi = last + up if last > 0 else min(last + down, up)
  most, least = (max(0.0, min(300.0, 300 + 4 * (65 + s * 100 * hand))) for s in (1, -1))
  return int(np.clip(np.clip(int(round(torque * 300)), -least, most), lo, hi))   # the driver first, then the steps


def test_no_speed_is_no_trouble():
  assert math.isfinite(Rig(True)(0.0, 100, 50))


@pytest.mark.parametrize("start, peak, out", [(15, 150, 2.0), (15, 90, 2.65), (16.5, 75, 2.3), (19, 75, 2.0)])
def test_the_stock_command_after_the_turn(start, peak, out):
  """Into the turn with the wheel a fifth short, held, speeding up from 15 to 35 km/h and out again from `out` s on, each
  controller told when its own torque was limited: once out of it nothing is left over, in the command or in the
  integrator."""
  on, off = pair()
  most, last = 0.0, [0, 0]
  limited = [False, False]
  for k in range(650):
    t = k / 100
    turn = min(t, 1.0) if t < out else max(0.0, out + 1 - t)
    rate = -0.8 * peak if out <= t < out + 1 else (0.8 * peak if t < 1 else 0.0)
    v_kph = start if t < 2 else min(35.0, start + (t - 2) * (35 - start) / 3)
    sent = []
    for n, r in enumerate((on, off)):
      sent.append(r(v_kph, peak * turn, 0.8 * peak * turn, rate, limited=limited[n]))
      if k % 3 == 0:
        last[n] = limits(last[n], sent[n])
      limited[n] = abs(sent[n] - last[n] / 300) > 1e-2
    most = max(most, sent[0] - sent[1])
    if v_kph >= 18:
      assert on.lc.pid.i == off.lc.pid.i, t
    if t >= out + 1:
      assert sent[0] == sent[1], t
  assert (most > 0.03) == (start < 18)
  assert last[0] == last[1]


@pytest.mark.parametrize("name", ["CHEVROLET_TRAILBLAZER", "CHEVROLET_MALIBU_ASCM", "CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT"])
def test_no_other_car(name):
  assert lt.NNFF_LOW_SPEED_PUSH_CARS == (TRAVERSE,)
  assert not make(name, True, 0)[0].low_speed_push_car


def test_the_torque_taken_off_comes_back_at_once_and_starts_from_nothing_after_the_driver():
  on, off = pair()
  step = lt.LOW_SPEED_EASE_IN * 0.01

  def less(wheel, **k):
    return off(15, 130, wheel, **k) - on(15, 130, wheel, **k)

  less(130)
  assert less(182) == pytest.approx(step, rel=1e-3)
  for _ in range(60):
    most = less(182)
  assert most > 5 * step
  assert less(182, pressed=True) == 0.0
  assert less(182) == pytest.approx(step, rel=1e-3)
  for _ in range(60):
    less(182)
  assert less(130) == 0.0
  for _ in range(60):
    less(90)                 # pushed now
  assert less(182) == 0.0    # the other way: from nothing
  assert less(182) == pytest.approx(step, rel=1e-3)


def test_in_over_time_out_at_once_and_from_nothing_after_the_driver(push_alone):
  on, off = pair()
  step = lt.LOW_SPEED_PUSH_IN * 0.01

  def extra(wheel, **k):
    return on(15, 177, wheel, **k) - off(15, 177, wheel, **k)

  extra(177)
  more = [extra(110) for _ in range(60)]
  assert np.diff([0.0, *more]).max() <= step + 1e-9
  assert more[9] == pytest.approx(10 * step, rel=1e-3) and more[-1] > 0.1
  assert extra(177) == 0.0                        # there: out at once
  assert extra(110) == pytest.approx(step, rel=1e-3)
  for _ in range(60):
    extra(110)
  assert extra(110, pressed=True) == 0.0          # the driver: out at once
  assert extra(110) == pytest.approx(step, rel=1e-3)
  extra(110, active=False)
  assert extra(110) == pytest.approx(step, rel=1e-3)


def loop(push, v_kph, target, damping=1.0, delay=5, seconds=7.0, out=math.inf, swing=0.0):
  """Closed loop on the wheel fitted to the logged slow turns (2026-12-27): EPS 2.957 Nm at full command, 0.05 s of dead
  time, a spring that saturates with the angle, viscous and Coulomb friction; the GM limits of the port. In over 1.5 s,
  from `out` s on out at 100 deg/s; `swing` deg up and down every 0.8 s from 2 s on. The wheel, the request, the torque."""
  rig = Rig(push)
  K, B, A0, A1, T, F, WS = 686.2, 6.19 * damping, 1.75, 0.46, 79.0, 0.31, 0.5
  v, th, w, lag, last, hist, limited = v_kph / 3.6, 0.0, 0.0, 0.0, 0, [0.0] * delay, False
  wheel = []
  for k in range(int(seconds * 100)):
    asked = max(0.0, min(abs(target), abs(target) * k / 150, abs(target) - 100 * (k / 100 - out)))
    asked += swing * float(np.interp(k, [200, 250], [0.0, 1.0])) * math.sin(2 * math.pi * k / 80)
    torque = rig(v_kph, math.copysign(asked, target), th, w, limited=limited)
    if k % 3 == 0:
      last = limits(last, torque)
    limited = abs(torque - last / 300) > 1e-2
    hist.append(last / 300)
    lag += (1 - math.exp(-0.01 / 0.03)) * (hist.pop(0) - lag)
    w += 0.01 * (K * (2.957 * lag - (A0 + A1 * (v / 5) ** 2) * math.tanh(th / T)) - B * w)
    w = math.copysign(max(abs(w) - K * F * 0.01 * math.tanh(abs(w) / WS + 1e-9), 0.0), w)
    th += 0.01 * w
    wheel.append((th, asked, last / 300))
  th, asked, sent = np.array(wheel).T
  return th * math.copysign(1, target), asked, sent * math.copysign(1, target)


@pytest.mark.parametrize("v_kph, target", [(12, 120), (15, 177), (16, -150)])
def test_the_wheel_gets_closer_in_closed_loop(v_kph, target):
  on, off = (loop(push, v_kph, target)[0] for push in (True, False))
  short_on, short_off = (abs(target) - np.mean(x[400:]) for x in (on, off))
  assert short_off > 12.0
  assert short_on < 0.8 * short_off
  assert on.max() < abs(target) * 1.1


@pytest.mark.parametrize("v_kph, target", [(11, 80), (11, 120), (14, -80)])
@pytest.mark.parametrize("damping, delay", [(0.5, 5), (0.7, 5), (1.0, 10)])
def test_a_livelier_wheel_does_not_cycle(v_kph, target, damping, delay):
  """Without the look ahead the first of these swing by 15-21 deg (standard deviation) for good."""
  assert np.std(loop(True, v_kph, target, damping, delay)[0][400:]) < 2.0


@pytest.mark.parametrize("v_kph, target", [(12, 120), (15, 177), (14, -90)])
def test_out_of_the_turn_no_further_past_the_request_than_before(v_kph, target, push_alone):
  """It gets further into the turn, yet lags the falling request by less."""
  past = [max(0.0, *(th - asked)[400:]) for th, asked, _ in (loop(push, v_kph, target, out=4.0) for push in (True, False))]
  assert past[0] < past[1]


@pytest.mark.parametrize("target", [200, -200])
@pytest.mark.parametrize("v_kph", [13, 16])
def test_no_letting_go_and_taking_hold_for_a_swinging_request(v_kph, target):
  """200 deg give or take 12 every 0.8 s: taking the torque off as soon as the request falls made it drop to 0.36 and come
  back to 0.92 every time (2026-12-27 review), the wheel no closer to the request."""
  (th, asked, on), (th0, _, off) = (loop(push, v_kph, target, seconds=9.0, swing=12.0) for push in (True, False))
  assert on[300:].min() > min(off[300:].min(), 0.55) - 0.03
  assert np.abs(th - asked)[300:].mean() < np.abs(th0 - asked)[300:].mean() + 0.2


def heavy_loop(push, v_kph, request, seconds=8.0, light=1.0, hand=lambda t: 0.0):
  """Closed loop on the wheel fitted again (2026-12-29) to 767 hands-off stretches of 1.5 s from 312-32a and 35e-36b:
  0.63 Nm of friction near the centre, a spring steep at first, 0.06 s of its own lag. `light` scales friction and damping,
  `hand` is the driver's torque on the wheel over time (Nm, left positive)."""
  rig = Rig(push)
  A0, A1, T, G, F0, F1, TF, B0, B1, TAU = 0.722, 0.366, 18.32, 0.542, 0.164, 0.471, 138.3, 0.007, 0.004, 0.06
  v, th, w, lag, last, hist, limited, out = v_kph / 3.6, 0.0, 0.0, 0.0, 0, [0.0] * 2, False, []
  for k in range(int(seconds * 100)):
    asked = request(k / 100)
    driver = float(hand(k / 100))
    torque = rig(v_kph, asked, th, w, abs(driver) > 1.0, limited=limited, hand=driver)
    if k % 3 == 0:
      last = limits(last, torque, driver)
    limited = abs(torque - last / 300) > 1e-2
    hist.append(last / 300)
    lag += (1 - math.exp(-0.01 / 0.03)) * (2.957 * hist.pop(0) - lag)
    near = math.exp(-abs(th) / TF)
    left = lag + driver - (A0 + A1 * (v / 5) ** 2) * math.tanh(th / T) - G * th / 100
    speed = math.copysign(max(abs(left) - light * (F0 + F1 * near), 0.0) / (light * (B0 + B1 * near)), left)
    w += (1 - math.exp(-0.01 / TAU)) * (speed - w)
    th += 0.01 * w
    out.append((th, asked, last / 300))
  return np.array(out).T


@pytest.mark.parametrize("v_kph, target", [(11, 45), (13, -50), (15, 60)])
def test_a_heavy_wheel_gets_closer_in_a_gentle_turn(v_kph, target):
  """Without going past the request or moving once it is there."""
  on, off = (heavy_loop(push, v_kph, lambda t: target * min(t / 1.5, 1.0))[0] * math.copysign(1, target) for push in (True, False))
  assert abs(target) - np.mean(on[500:]) < abs(target) - np.mean(off[500:]) - 1.5
  assert on.max() < abs(target)
  assert np.ptp(on[500:]) < 0.5


@pytest.mark.parametrize("v_kph", [11, 15])
@pytest.mark.parametrize("light", [1.0, 0.5])
@pytest.mark.parametrize("period, swing", [(0.7, 4), (1.0, 8), (2.0, 8)])
def test_a_swinging_request_does_not_swing_the_wheel_further(v_kph, light, period, swing):
  def request(t):
    return 45 * min(t / 1.5, 1.0) + swing * float(np.interp(t, [2, 2.5], [0, 1])) * math.sin(2 * math.pi * t / period)
  (th, asked, _), (th0, _, _) = (heavy_loop(push, v_kph, request, light=light) for push in (True, False))
  assert np.ptp(th[400:]) < max(1.1 * 2 * swing, 1.1 * np.ptp(th0[400:]))
  assert np.abs(th - asked)[400:].mean() < np.abs(th0 - asked)[400:].mean() + 0.2


@pytest.mark.parametrize("v_kph", [11, 13, 15])
@pytest.mark.parametrize("peak", [45, 65, -65, 90])
@pytest.mark.parametrize("rise, hold, most", [(1.5, 0.0, 3.0), (3.0, 0.0, 5.0), (3.0, 0.2, 3.0)])   # the second: a known limit
def test_a_sharp_turn_goes_little_further_past_the_request(v_kph, peak, rise, hold, most, push_alone, monkeypatch):
  """In over `rise` s and out at 100 deg/s at once (review, 2026-12-30: 15.7 -> 22.4 deg past at 13 km/h with all of the
  request's rise counted), against the push without the rise and with its first thresholds."""
  def past():
    th, asked, _ = heavy_loop(True, v_kph, lambda t: peak * max(0.0, min(t / rise, 1.0, 1.0 - (t - rise - hold) * 100 / abs(peak))),
                              seconds=rise + 2.5)
    return ((th - asked) * math.copysign(1, peak))[int(rise * 100):].max()
  now = past()
  monkeypatch.setattr(lt, "LOW_SPEED_PUSH_CLIMB_MAX", 0.0)
  monkeypatch.setattr(lt, "LOW_SPEED_PUSH_SETPOINT_BP", [1.0, 2.0])
  assert now < past() + most


# the torque gathered for a wheel that stays short of the target (2026-12-30)
@pytest.mark.parametrize("s", [1, -1])
@pytest.mark.parametrize("setpoint, measurement, target, wheel, rate, wheel_deg, expect", [
  (5.0, 4.0, 5.0, 4.0, 0.0, 0, 0.3), (5.0, 4.25, 5.0, 4.25, 0.0, 0, 0.3),        # 15% short and more: all of the rate
  (5.0, 4.5, 5.0, 4.5, 0.0, 0, 0.15), (5.0, 4.75, 5.0, 4.75, 0.0, 0, 0.0),       # 10%, 5%: what there is stays
  (5.0, 4.0, 5.0, 4.0, 0.0, 25, 0.3), (5.0, 4.0, 5.0, 4.0, 0.0, 37.5, 0.15), (5.0, 4.0, 5.0, 4.0, 0.0, 50, 0.0),   # turning well
  (5.0, 4.0, 5.0, 4.0, 0.0, -10, 0.3), (5.0, 4.0, 5.0, 4.0, 0.0, -25, 0.15), (5.0, 4.0, 5.0, 4.0, 0.0, -40, 0.0),  # turning back
  (5.0, 4.0, 5.0, 4.0, 3.0, 0, 0.3), (5.0, 4.0, 4.97, 4.0, -0.1, 0, 0.3),        # rising, falling by ~3 deg/s: still short
  (5.0, 4.0, 4.9, 4.0, -0.2, 0, -6.0),                                          # falling
  (5.0, 4.5, 5.0, 5.0, 0.0, 30, -6.0), (5.0, 5.0, 5.0, 5.0, 0.0, 0, -6.0), (5.0, 6.0, 5.0, 6.0, 0.0, 0, -6.0),     # there, soon or already
  (5.0, 4.0, 0.0, 4.0, 0.0, 0, -6.0), (0.0, 1.0, 0.0, 1.0, 0.0, 0, -6.0),
  (5.0, 4.0, 5.0, math.nan, 0.0, 0, -6.0), (5.0, 4.0, 5.0, 4.0, 0.0, math.nan, -6.0),
])
def test_how_fast_the_torque_gathers(s, setpoint, measurement, target, wheel, rate, wheel_deg, expect):
  got = lt.low_speed_hold_step(s * setpoint, s * measurement, s * target, s * wheel, s * rate, wheel_deg)
  assert got == pytest.approx(expect, abs=1e-9)


@pytest.mark.parametrize("hand, expect", [
  (1.0, 0.3), (0.0, 0.3), (-0.25, 0.3), (-0.325, 0.15), (-0.4, 0.0), (-0.5, -1.0), (-0.6, -2.0), (-1.5, -2.0), (math.nan, -6.0)])
def test_how_fast_it_gathers_against_the_driver(hand, expect):
  """-0.1 to -0.25 Nm is what the sensor shows hands off while the wheel stands (316-32a, 35e-36b)."""
  assert lt.low_speed_hold_step(5.0, 4.0, 5.0, 4.0, 0.0, 0, hand) == pytest.approx(expect, abs=1e-9)


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("first", [0, 300])
def test_nothing_is_kept_for_when_the_driver_lets_go(side, first):
  """Review, 2026-12-30: 0.99 Nm against it for 3 s is not steeringPressed, the car took 164 of 300 while the command went to 300,
  and once the driver let go the car's followed within 0.2 s."""
  on, off = pair()
  for r in (on, off):
    for _ in range(first):
      r(13, side * 60, side * 49)
    for _ in range(300):
      r.last = r(13, side * 60, side * 49, hand=side * -0.99, limited=True)
    assert r.lc.low_speed_hold == 0.0
    for _ in range(18):
      r.last = r(13, side * 60, side * 49)
  assert on.last * side <= off.last * side + 0.35     # the push itself is the rest
  assert 0.0 <= on.lc.low_speed_hold * side < 0.06


@pytest.mark.parametrize("v_kph, target", [(11, 45), (13, 60), (15, -90)])
@pytest.mark.parametrize("hand", [0.4, 0.5, 0.65, 0.98])
def test_the_wheel_does_not_jump_when_the_driver_lets_go(v_kph, target, hand, monkeypatch):
  """The driver holds it from the way in on. Taking it once it stands closer to the request they turn it back further, and it comes
  back faster (up to 33 deg/s at 0.98 Nm, not past the request) with nothing gathered any more."""
  side = math.copysign(1, target)
  def fastest():
    th = side * heavy_loop(True, v_kph, lambda t: target * min(t / 1.5, 1.0), 5.0,
                           hand=lambda t: -side * hand * float(np.interp(t, [0.8, 0.9, 3.8, 3.9], [0, 1, 1, 0])))[0]
    return np.diff(th[380:]).max() * 100
  now = fastest()
  monkeypatch.setattr(lt, "LOW_SPEED_HOLD_MAX", 0.0)
  assert now < fastest() + 5.0


def gathered(side=1, wheel=54, target=60, v_kph=13, n=100):
  """A controller that has gathered some for a wheel standing 10% short."""
  rig = Rig()
  for _ in range(n):
    rig(v_kph, side * target, side * wheel)
  return rig


@pytest.mark.parametrize("side", [1, -1])
def test_it_gathers_while_the_wheel_stays_short_and_stays_once_it_is_there(side):
  rig = gathered(side)
  some = side * rig.lc.low_speed_hold
  assert some == pytest.approx(0.15, rel=0.05)      # 1 s at half the rate
  for _ in range(100):
    rig(13, side * 60, side * 58)                   # 3% short: neither more nor less
  assert side * rig.lc.low_speed_hold == pytest.approx(some)
  for _ in range(400):
    rig(13, side * 60, side * 54)
  assert side * rig.lc.low_speed_hold == pytest.approx(lt.LOW_SPEED_HOLD_MAX)
  assert rig.lc.pid.i == gathered(side, n=1).lc.pid.i


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("v_kph, target, wheel, rate, pressed, frames", [
  (13, 60, 61, 0, False, 8),                        # past the target
  (13, 60, 54, 40, False, 8),                       # there within 0.35 s
  (13, 60, 54, 0, True, 1),                         # the driver
  (13, -60, 54, 0, False, 1),                       # a request for the other side
  (13, 25, 20, 0, False, 1), (17.3, 60, 54, 0, False, 1), (30, 60, 54, 0, False, 1),   # nearly straight, faster
  (13, 60, 54, math.nan, False, 8),
])
def test_it_is_let_go(side, v_kph, target, wheel, rate, pressed, frames):
  rig = gathered(side, n=300)
  assert side * rig.lc.low_speed_hold > 0.35
  for _ in range(frames):
    rig(v_kph, side * target, side * wheel, side * rate, pressed)
  assert side * rig.lc.low_speed_hold <= 0.0 if target < 0 else rig.lc.low_speed_hold == 0.0


@pytest.mark.parametrize("side", [1, -1])
def test_it_is_let_go_for_a_falling_request(side):
  rig = gathered(side, n=300)
  for k in range(20):
    rig(13, side * (60 - 0.3 * k), side * 50)       # 30 deg/s
  assert rig.lc.low_speed_hold == 0.0


def test_it_starts_from_nothing_after_steering_was_off():
  rig = gathered(n=300)
  rig(13, 60, 54, active=False)
  assert rig.lc.low_speed_hold == 0.0
  rig(13, 60, 54)
  assert 0.0 <= rig.lc.low_speed_hold < 0.004


def test_it_goes_with_the_speed_and_not_at_once():
  rig, last = gathered(n=300), None
  for k in range(100):
    rig(15 + 0.025 * k, 60, 54)                     # to 17.5 km/h in 1 s
    if last is not None:
      assert last - rig.lc.low_speed_hold < 0.01
    last = rig.lc.low_speed_hold
  assert last == 0.0


@pytest.mark.parametrize("side", [1, -1])
def test_never_more_than_the_full_command(side):
  rig = Rig()
  for _ in range(300):
    out = rig(13, side * 150, side * 70)
  assert side * out == pytest.approx(1.0) and side * rig.lc.low_speed_hold >= 0.0
  assert side * (out - rig.lc.low_speed_hold) <= 1.0 + 1e-9


@pytest.mark.parametrize("v_kph", [11, 13, 15.5])
@pytest.mark.parametrize("target", [40, -50, 70, 90])
@pytest.mark.parametrize("light", [1.0, 0.6])
def test_a_heavy_wheel_ends_up_at_the_request(v_kph, target, light):
  """8 deg short on average without it (2026-12-30), and it stands still there: friction and damping cut to 60% too."""
  th = heavy_loop(True, v_kph, lambda t: target * min(t / 1.5, 1.0), light=light)[0] * math.copysign(1, target)
  assert abs(target) - np.mean(th[600:]) < 0.06 * abs(target) + 0.5
  assert th.max() < 1.03 * abs(target)
  assert np.ptp(th[600:]) < 0.5


@pytest.mark.parametrize("plant", [loop, heavy_loop])
@pytest.mark.parametrize("v_kph, target", [(11, 60), (12, 120), (14, -90), (15, 45)])
def test_the_wheel_is_hardly_later_out_of_the_turn(plant, v_kph, target, monkeypatch):
  """A wheel that is at the request when that falls at 100 deg/s passes it by more degrees than one that was 10-15 short
  (nothing can turn it round at once: 20-28 deg at the least). What counts: half way out at nearly the same time, and
  hardly further to the other side (the first wheel is too light at small angles and swings there anyway: 23 -> 28 deg)."""
  half, other = [], []
  for most in (lt.LOW_SPEED_HOLD_MAX, 0.0):
    monkeypatch.setattr(lt, "LOW_SPEED_HOLD_MAX", most)
    if plant is loop:
      th = loop(True, v_kph, target, out=4.0)[0]
    else:
      th = heavy_loop(True, v_kph, lambda t: target * max(0.0, min(t / 1.5, 1.0, 1.0 - (t - 4.0) * 100 / abs(target))), 7.0)[0]
      th = th * math.copysign(1, target)
    out = np.flatnonzero(th[400:] < abs(target) / 2)
    assert len(out) and th[400] > abs(target) / 2
    half.append(out[0] / 100)
    other.append(-min(0.0, th[400:].min()))
  assert half[0] < half[1] + 0.08
  assert other[0] < other[1] + (6.0 if plant is loop else 2.0)
