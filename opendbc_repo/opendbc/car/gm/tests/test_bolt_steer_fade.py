"""Bolt without ACC: slowing down to the minimum steer speed, the LKA torque is back at zero when the steering ends there
(user request 2026-12-29). Real GM CarController on a simulated bus that echoes every command, with the speed and the
deceleration as the car reports them: wheel speeds in steps of 0.0311 km/h through carState's Kalman filter."""
import itertools

import numpy as np
import pytest

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.simple_kalman import KF1D, get_kalman_gain
from opendbc.car.gm.steer_fade import LowSpeedSteerFade
from opendbc.car.gm.tests.test_display_speed import MemoryParams, runtime, build_cp, controller_state  # noqa: F401
from opendbc.car.gm.tests.test_traverse_steering_timing import violations_at_any_phase
from opendbc.car.gm.values import CAR, DBC

START_NS = 1_000_000_000
KPH = 1 / 3.6
MIN = 12 * KPH
WHEEL_STEP = 0.0311 * KPH
EPS_STEP = 0.035  # Nm per 10 ms
UP, DOWN, MAX = 20, 25, 300


def measured(speeds):
  """[(vEgo, aEgo)] as CarStateBase.update_speed_kf makes them"""
  a, c = [[1., DT_CTRL], [0., 1.]], [[1., 0.]]
  gain = get_kalman_gain(DT_CTRL, np.array(a), np.array(c), np.array([[0., 0.], [0., 100.]]), 0.3)
  kf = KF1D(x0=[[speeds[0]], [0.]], A=a, C=c[0], K=gain)
  return [tuple(float(x) for x in kf.update(round(v / WHEEL_STEP) * WHEEL_STEP)) for v in speeds]


class Drive:
  def __init__(self, sent, eps, speeds):
    self.sent = sent      # (active, torque, counter, frame) of every 0x180
    self.eps = eps        # Nm per frame
    self.speeds = speeds  # vEgo per frame

  def left(self):
    """Nm the EPS still gives when the steering ends, before that frame takes any of it back"""
    return abs(self.eps[next(i for i, v in enumerate(self.speeds) if v <= MIN) - 1])

  def torque_at(self, kph):
    frame = next(i for i, v in enumerate(self.speeds) if v <= kph * KPH)
    return [t for _, t, _, f in self.sent if f <= frame][-1]


def drive(runtime, monkeypatch, speeds, torque=1.0, candidate=CAR.CHEVROLET_BOLT_CC, fade=True, active=None, driver=0.,  # noqa: F811
          params=None, joystick=False):
  """speeds: m/s per 10 ms. torque: actuators.torque, or a function of the frame"""
  class Custom(MemoryParams):
    def __init__(self, *args):
      super().__init__(*args)
      self.values.update(params or {})

  monkeypatch.setattr(runtime.controller, "Params", Custom)
  controller = runtime.controller.CarController(DBC[candidate], build_cp(runtime, candidate, alpha=False))
  controller.joystick_mode = joystick
  if not fade:
    controller.steer_fade = None
  state = controller_state()
  sent, eps, echo, command, on = [], [0.], None, 0, False
  measurements = measured(speeds)
  for frame, (v, a) in enumerate(measurements):
    state.out.vEgo, state.out.aEgo, state.out.steeringTorque = v, a, driver
    on = v > MIN if active is None else active(frame)
    cc = structs.CarControl(enabled=True, latActive=on)
    cc.actuators.torque = (torque(frame) if callable(torque) else torque) if on else 0.
    state.cam_lka_steering_cmd_counter = frame // 10 % 4
    state.loopback_lka_steering_cmd_updated = echo == frame
    if echo == frame:
      state.loopback_lka_steering_cmd_ts_nanos = START_NS + (frame * 10 - 4) * 1_000_000
    _, sends = controller.update(cc.as_reader(), state, START_NS + frame * 10_000_000)
    for addr, data, _bus in sends:
      if addr == 0x180:
        raw = ((data[0] & 0x7) << 8) | data[1]
        command = raw - 2048 if raw & 0x400 else raw
        sent.append((bool(data[0] & 0x8), command, (data[0] >> 4) & 0x3, frame))
        echo = frame + 1
    eps.append(eps[-1] + max(-EPS_STEP, min(EPS_STEP, (command / 100 if on else 0.) - eps[-1])))
  return Drive(sent, eps[1:], [v for v, _ in measurements])


def slowing(decel, start=25., end=10., steady=100):
  """decel: m/s^2, or a function of (frame since it began, m/s)"""
  v, speeds = start * KPH, [start * KPH] * steady
  while v > end * KPH:
    v -= (decel(len(speeds) - steady, v) if callable(decel) else decel) * 0.01
    speeds.append(v)
  return speeds


@pytest.mark.parametrize("decel", [0.1, 0.3, 0.6, 1.0, 1.5, 2.0, 3.0])
@pytest.mark.parametrize("torque", [1.0, -1.0, 0.4, -0.1])
def test_no_torque_is_left_when_the_steering_ends(runtime, monkeypatch, decel, torque):  # noqa: F811
  speeds = slowing(decel)
  assert drive(runtime, monkeypatch, speeds, torque).left() <= 0.02
  assert drive(runtime, monkeypatch, speeds, torque, fade=False).left() >= abs(torque) * 3 - 0.05


@pytest.mark.parametrize("start, decel", [(15., 1.), (15., 1.5), (15., 2.), (17., 3.), (17., lambda i, v: 0.01 * i)])
def test_braking_too_late_for_the_eps_leaves_little_more_than_it_must(runtime, monkeypatch, start, decel):  # noqa: F811
  """Full torque and too little time: the EPS cannot be back at zero, whatever is sent."""
  speeds = slowing(decel, start=start)
  run = drive(runtime, monkeypatch, speeds)
  seconds = (next(i for i, v in enumerate(run.speeds) if v <= MIN) - 100) / 100
  # 3.5 Nm/s from the first frame of braking on; aEgo and three commands of 25 per 0.1 s come after it
  assert run.left() <= max(0., 3. - 3.5 * seconds) + 0.6
  assert run.left() <= drive(runtime, monkeypatch, speeds, fade=False).left()


@pytest.mark.parametrize("decel", [1., 2., 3., 4.])
@pytest.mark.parametrize("steering_before", [False, True])
def test_steering_is_back_right_after_braking_for_a_turn(runtime, monkeypatch, decel, steering_before):  # noqa: F811
  """Braking to 15 km/h, the lowest speed asked for in a turn, and steering there (Codex review 2026-12-30: 4 s without)."""
  turn = 15 * KPH
  speeds = [turn + decel] * 100 + [turn + decel - decel * 0.01 * i for i in range(1, 101)] + [turn] * 200
  run = drive(runtime, monkeypatch, speeds, active=lambda frame: steering_before or frame >= 200)
  reached = {need: next(frame for _, t, _, frame in run.sent if frame >= 200 and t >= need) - 200 for need in (150, 300)}
  assert reached[150] <= 45 and reached[300] <= 70   # 21 and 42 without the fade


def test_steering_is_back_after_braking_to_just_above_the_minimum(runtime, monkeypatch):  # noqa: F811
  speeds = [13 * KPH + 2.] * 100 + [13 * KPH + 2. - 0.02 * i for i in range(1, 101)] + [13 * KPH] * 200
  run = drive(runtime, monkeypatch, speeds)
  assert next(frame for _, t, _, frame in run.sent if frame >= 200 and t == 300) - 200 <= 150


@pytest.mark.parametrize("speeds", [
  slowing(lambda i, v: 0.01 * i, start=19.),                              # braking that builds up by 1 m/s^3
  slowing(0.02, start=13.5, end=11.9),                                    # so slow that aEgo crosses zero
  slowing(lambda i, v: 1. if v > 12.68 * KPH else 0.08, start=17., end=11.9),
  slowing(lambda i, v: 1.2 if i // 20 % 2 else 0.05, start=15., end=11.5),  # comes and goes
  slowing(lambda i, v: 0.05 if i // 30 % 2 else 1.2, start=17., end=11.5),
  slowing(lambda i, v: 0.05 if i // 50 % 2 else 1.2, start=17., end=11.5),
])
@pytest.mark.parametrize("late", [0, 1, 2])
def test_uneven_braking_leaves_none_either_whatever_the_send_phase(runtime, monkeypatch, speeds, late):  # noqa: F811
  assert drive(runtime, monkeypatch, speeds[:1] * late + speeds).left() <= 0.05


def test_the_send_phase_moves_the_torque_by_two_steps_at_most(runtime, monkeypatch):  # noqa: F811
  """It once decided between 0 and 300 for seconds (Codex review 2026-12-30)."""
  speeds = slowing(lambda i, v: 1. if v > 12.68 * KPH else 0.08, start=17., end=11.9)
  runs = []
  for late in range(3):
    run = drive(runtime, monkeypatch, speeds[:1] * late + speeds)
    runs.append([next(t for _, t, _, f in reversed(run.sent) if f <= frame + late) for frame in range(120, len(speeds))])
  assert max(max(at) - min(at) for at in zip(*runs, strict=True)) <= 2 * DOWN


@pytest.mark.parametrize("late", [0, 1, 2])
def test_a_slow_custom_down_step_does_not_miss_the_fade(runtime, monkeypatch, late):  # noqa: F811
  """Also when what is asked for is already zero and only the last command is still above the limit."""
  custom = {"CustomSteerDeltaUp": 3, "CustomSteerDeltaDown": 5}
  speeds = slowing(1.0, start=22., steady=400 + late)
  for torque in (1.0, lambda frame: 1.0 if frame < 600 else 0.):
    assert drive(runtime, monkeypatch, speeds, torque, params=custom).left() <= 0.02


def test_it_stays_active_with_full_torque_until_it_has_to_fall(runtime, monkeypatch):  # noqa: F811
  run = drive(runtime, monkeypatch, slowing(1.0))
  last_on = [s for s in run.sent if s[0]][-1]
  assert last_on[1] == 0 and run.speeds[last_on[3]] < 12.2 * KPH  # the active bit stays until the minimum speed
  assert run.torque_at(17.5) == 300 and run.torque_at(14.5) > 90
  assert drive(runtime, monkeypatch, slowing(0.3)).torque_at(14.5) == 300


@pytest.mark.parametrize("speeds", [
  [12.3 * KPH] * 400,                                           # steady just above the minimum
  [12.05 * KPH + 0.005 * i for i in range(400)],                # pulling away
  slowing(1.0, start=60., end=30.),                             # slowing down well above it
])
def test_steering_is_untouched_when_not_slowing_to_the_minimum(runtime, monkeypatch, speeds):  # noqa: F811
  runs = [drive(runtime, monkeypatch, speeds, fade=fade).sent for fade in (True, False)]
  assert runs[0][-60:] == runs[1][-60:] and runs[0][-1][1] == 300


def test_steering_returns_after_a_dip(runtime, monkeypatch):  # noqa: F811
  down = slowing(0.8, start=16., end=12.3)
  run = drive(runtime, monkeypatch, down + [down[-1] + 0.005 * i for i in range(300)])
  assert min(t for _, t, _, frame in run.sent if frame > 100) < 60 and run.sent[-1][1] == 300


def test_a_reading_that_is_not_a_number_does_not_raise(runtime):  # noqa: F811
  nan = float("nan")
  for v, a in ((nan, -0.5), (5., nan), (nan, nan)):
    fade = LowSpeedSteerFade(MIN, DT_CTRL)
    fade.update(v, a)
    assert fade.allowed >= 0.   # not nan
    fade.update(20., -1.)
    assert fade.allowed > 300


@pytest.mark.parametrize("decel", [0.6, 2.0])
@pytest.mark.parametrize("custom", [{}, {"CustomSteerDeltaUp": 3, "CustomSteerDeltaDown": 5}])
@pytest.mark.parametrize("driver", [0., 1.2, -1.2, -2.])
@pytest.mark.parametrize("torque", [1., -1.])
def test_panda_limits_counter_and_spacing_stay_valid(runtime, monkeypatch, decel, custom, driver, torque):  # noqa: F811
  run = drive(runtime, monkeypatch, slowing(decel, steady=400), torque, params=custom, driver=driver)
  assert run.left() <= 0.02
  assert violations_at_any_phase([(frame * 10_000, t) for _, t, _, frame in run.sent]) == {}
  # the panda's driver torque limit (safety_gm.h: allowance 65, factor 4), reached by at least 25 per command
  raw, last = round(driver * 100), 0
  highest, lowest = min(MAX, MAX + (65 + raw) * 4), max(-MAX, -MAX + (-65 + raw) * 4)
  for active, t, _, _ in run.sent:
    assert max(min(lowest, 0), -MAX) <= t <= min(max(highest, 0), MAX) or abs(t) <= abs(last) - DOWN
    assert abs(t) <= abs(last) + UP and (active or t == 0)
    last = t
  for a, b in itertools.pairwise(run.sent[2:]):
    assert (a[2] + 1) % 4 == b[2] and 3 <= b[3] - a[3] <= 10


def test_switching_off_by_the_driver_stays_immediate(runtime, monkeypatch):  # noqa: F811
  run = drive(runtime, monkeypatch, slowing(1.0), active=lambda frame: frame < 120)
  off = next(i for i, s in enumerate(run.sent) if s[3] >= 120)
  assert run.sent[off - 1][:2] == (True, 300)
  assert run.sent[off][:2] == (False, 0) and run.sent[off][3] - run.sent[off - 1][3] == 3


# the Yukon CC has no torque parameters, so no controller can be built for it
@pytest.mark.parametrize("candidate", [c for c in CAR if c not in (CAR.CHEVROLET_BOLT_CC, CAR.GMC_YUKON_CC)])
def test_no_other_gm_car_takes_it(runtime, candidate):  # noqa: F811
  assert runtime.controller.CarController(DBC[candidate], build_cp(runtime, candidate, alpha=False)).steer_fade is None


def test_the_remote_control_keeps_its_ramps(runtime, monkeypatch):  # noqa: F811
  runs = [drive(runtime, monkeypatch, slowing(1.0), joystick=True, fade=fade).sent for fade in (True, False)]
  assert runs[0] == runs[1]
