"""When openpilot pulls the regen paddle of a Bolt No-ACC with a comma pedal (bolt_cc_paddle.py). The numbers are from the
first drives of a 2019 Bolt EV: the plan asked for -1.5 at most while the pedal command stayed above -0.6."""
import pytest

from opendbc.car import structs
from opendbc.car.gm.bolt_cc_paddle import MIN_OFF_COMMANDS, MIN_ON_COMMANDS, PRESS_COMMANDS, RELEASE_COMMANDS, \
  SHORT_LIFTED_COMMANDS, SHORT_PRESS_COMMANDS, BoltCcRegenPaddle
from opendbc.car.gm.tests.test_bolt_acc_pedal import bolt_cp, drive_inputs
from opendbc.car.gm.tests.test_display_speed import MemoryParams, runtime  # noqa: F401
from opendbc.car.gm.values import CAR, DBC

GearShifter = structs.CarState.GearShifter
KPH = 1 / 3.6


def run(paddle, commands, a_target, a_ego, v_ego=45 * KPH, lifted=True):
  return [paddle.decide(a_target, a_ego, v_ego, lifted) for _ in range(commands)]


@pytest.mark.parametrize("v_kph", (15, 30, 45, 60, 90))
def test_what_the_lifted_pedal_gives_needs_no_paddle(v_kph):
  assert not any(run(BoltCcRegenPaddle(), 200, -1.5, -1.6, v_kph * KPH))


@pytest.mark.parametrize("v_kph", (15, 30, 45, 60, 90))
def test_more_than_the_lifted_pedal_gives_is_paddled_at_once(v_kph):
  pressed = run(BoltCcRegenPaddle(), 20, -2.2, -0.5, v_kph * KPH)
  assert pressed.index(True) == PRESS_COMMANDS - 1 and all(pressed[PRESS_COMMANDS:])


def test_slowing_too_little_with_the_pedal_up_is_paddled():
  # downhill: -1.4 asked, -0.7 is all the lifted pedal gives
  pressed = run(BoltCcRegenPaddle(), 60, -1.4, -0.7)
  assert pressed.index(True) == SHORT_LIFTED_COMMANDS + SHORT_PRESS_COMMANDS - 1


def test_the_car_following_a_new_request_late_is_no_shortfall():
  paddle = BoltCcRegenPaddle()
  # the pedal comes up now and the car needs 0.4 s to follow
  assert not any(paddle.decide(-1.4, max(-1.5, -0.15 * i), 45 * KPH, True) for i in range(100))


def test_never_while_openpilot_presses_the_pedal():
  assert not any(run(BoltCcRegenPaddle(), 200, -2.5, -0.2, lifted=False))


def test_let_go_once_the_lifted_pedal_is_enough():
  paddle = BoltCcRegenPaddle()
  run(paddle, MIN_ON_COMMANDS + PRESS_COMMANDS, -2.2, -2.4)
  assert all(run(paddle, 50, -1.7, -2.4))  # still near what the lifted pedal gives
  pressed = run(paddle, 50, -1.2, -2.4)
  assert pressed.index(False) == RELEASE_COMMANDS - 1 and not any(pressed[RELEASE_COMMANDS:])


@pytest.mark.parametrize("a_target,lifted", ((-0.5, True), (-1.5, False)))
def test_let_go_once_little_is_asked_or_the_pedal_is_wanted(a_target, lifted):
  paddle = BoltCcRegenPaddle()
  run(paddle, MIN_ON_COMMANDS + PRESS_COMMANDS, -2.2, -2.0)
  assert run(paddle, 50, a_target, -1.0, lifted=lifted).index(False) == RELEASE_COMMANDS - 1


def test_downhill_it_stays_while_it_is_needed():
  paddle = BoltCcRegenPaddle()
  run(paddle, 60, -1.4, -0.7)
  assert all(run(paddle, 200, -1.4, -1.2))


def test_no_quick_repeat():
  paddle = BoltCcRegenPaddle()
  # a request that jumps between hard and gentle every 0.4 s
  pressed = [paddle.decide(-2.3 if i // 10 % 2 else -0.5, -1.5, 45 * KPH, True) for i in range(1000)]
  edges = [i for i in range(1, 1000) if pressed[i] != pressed[i - 1]]
  assert len(edges) > 10
  assert min(b - a for a, b in zip(edges, edges[1:], strict=False)) >= min(MIN_ON_COMMANDS, MIN_OFF_COMMANDS)


def controller_paddle(runtime, monkeypatch, gear=GearShifter.low, driver_regen=False, v_ego=45 * KPH,  # noqa: F811
                      a_target=-2.4, accel=-0.6):
  """The last paddle and pedal frames of a second of braking through the real CarController."""
  monkeypatch.setattr(runtime.controller, "Params", MemoryParams)
  controller = runtime.controller.CarController(DBC[CAR.CHEVROLET_BOLT_CC], bolt_cp(runtime, CAR.CHEVROLET_BOLT_CC, True, False))
  assert controller.bolt_cc_paddle is not None
  last = {}
  for tick in range(100):
    cc, cs = drive_inputs(150)
    cc.actuators.accel, cc.actuators.aTarget = accel, a_target
    cs.out.vEgo, cs.out.aEgo, cs.out.gearShifter, cs.out.regenBraking = v_ego, -1.8, gear, driver_regen
    cs.CP = controller.CP
    for addr, dat, _ in controller.update(cc.as_reader(), cs, 1_000_000_000 + tick * 10_000_000)[1]:
      last[addr] = bytes(dat)
  return last.get(0xBD, b"\0")[0] >> 4, last[0x200]


def test_controller_uses_the_plan_not_the_pedal_command(runtime, monkeypatch):  # noqa: F811
  paddle, pedal = controller_paddle(runtime, monkeypatch)
  assert paddle == 2 and not pedal[4] & 0x80
  assert controller_paddle(runtime, monkeypatch, a_target=-1.5, accel=-0.95)[0] == 0


@pytest.mark.parametrize("other", (dict(gear=GearShifter.drive), dict(driver_regen=True), dict(v_ego=2.5)))
def test_controller_limits_stay(runtime, monkeypatch, other):  # noqa: F811
  assert controller_paddle(runtime, monkeypatch, **other)[0] == 0
