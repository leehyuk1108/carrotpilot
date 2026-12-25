"""Traverse: control taken back at walking pace starts only when the plan asks to go (START_PLAN_MIN_ACCEL)."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

VALUES = {'StoppingAccel': -50., 'LongTuningKpV': 0., 'LongTuningKiV': 0., 'LongTuningKf': 100.}


@pytest.fixture
def control(monkeypatch):
  monkeypatch.setattr(longcontrol, 'Params', lambda: NS(get_float=lambda key: VALUES.get(key, 0.), get_bool=lambda key: False))

  def make(car='CHEVROLET_TRAVERSE', op_long=True):
    CP = NS(brand='gm', carFingerprint=car, openpilotLongitudinalControl=op_long, flags=0, startingState=True, startAccel=1.0,
            vEgoStarting=0.4, stopAccel=-0.5, stoppingDecelRate=2.0, enableGasInterceptorDEPRECATED=False,
            longitudinalTuning=NS(kpBP=[0.], kpV=[0.], kiBP=[0.], kiV=[0.], kf=1.))
    return LongControl(CP)
  return make


def step(lc, a_target, *, active=True, v=0.38, a_ego=-0.1, should_stop=False, gas=False, brake=False, soft_hold=0, frames=1, standstill=False):
  lead = NS(status=True, dRel=7.6, vLead=0.)
  cs = NS(vEgo=v, vEgoRaw=v, aEgo=a_ego, brakePressed=brake, gasPressed=gas, softHoldActive=soft_hold, standstill=False,
          cruiseState=NS(standstill=standstill), carrotCruise=0, vCruise=40.)
  plan = NS(aTarget=a_target, vTargetNow=v, jTargetNow=0., shouldStop=should_stop, hasLead=True, fcw=False,
            longitudinalPlanSource='lead0', cruiseCoastingTarget=0., cruiseCoastingPercent=0, cruiseTarget=40.)
  return [float(lc.update(active, cs, plan, (-3.5, 2.0), 0.01, NS(leadOne=lead, leadTwo=NS(status=False)))[0]) for _ in range(frames)]


def after_the_gas(lc):
  step(lc, -0.1, frames=30)
  step(lc, -0.1, active=False, gas=True, frames=20)
  assert lc.long_control_state == LongCtrlState.off


@pytest.mark.parametrize('a_target', [-1.1, -0.1, 0.0, 0.05, 0.1, float(np.float32(0.1))])
def test_a_plan_that_does_not_ask_to_go_is_followed_after_the_gas(control, no_creep, a_target):
  lc = control()
  after_the_gas(lc)
  assert step(lc, a_target, frames=20) == pytest.approx([a_target] * 20)
  assert lc.long_control_state == LongCtrlState.starting  # only the request waits


@pytest.fixture
def no_creep(monkeypatch):
  """The start's own request, without creep_start.py's brake-first ceiling (test_creep_start.py)."""
  monkeypatch.setattr(longcontrol, 'creep_start_supported', lambda CP: False)


def test_a_plan_that_asks_to_go_starts_as_before(control, no_creep):
  lc = control()
  after_the_gas(lc)
  assert step(lc, 0.3, v=0.2, frames=20) == [1.0] * 20 and lc.long_control_state == LongCtrlState.starting


def test_the_start_comes_when_the_plan_asks_for_it_later(control, no_creep):
  lc = control()
  after_the_gas(lc)
  step(lc, -0.1, v=0.0, frames=10)
  assert step(lc, 0.15, v=0.0) == [1.0] and lc.long_control_state == LongCtrlState.starting
  assert step(lc, 0.05, v=0.1) == [1.0]  # under way it is the start it always was
  assert step(lc, 0.5, v=0.5) == pytest.approx([0.5]) and lc.long_control_state == LongCtrlState.pid


def test_a_stop_after_the_gas_and_the_next_start_are_as_before(control, no_creep):
  lc = control()
  after_the_gas(lc)
  step(lc, -0.1, frames=5)
  assert step(lc, -0.1, v=0.25, should_stop=True, frames=40)[-1] == pytest.approx(-0.5, abs=0.03)
  assert lc.long_control_state == LongCtrlState.stopping
  assert step(lc, 0.0, v=0.0) == [1.0] and lc.long_control_state == LongCtrlState.starting  # the plan let go of the stop


@pytest.mark.parametrize('kw', [dict(brake=True), dict(standstill=True), dict(should_stop=True), dict(soft_hold=1)])
def test_stops_are_taken_at_once(control, kw):
  lc = control()
  after_the_gas(lc)
  step(lc, 0.3, **kw)
  assert lc.long_control_state == LongCtrlState.stopping


def test_rolling_past_starting_ends_the_wait_in_pid(control):
  lc = control()
  after_the_gas(lc)
  step(lc, -0.1)
  assert step(lc, -0.2, v=0.41, frames=2) == pytest.approx([-0.2] * 2) and lc.long_control_state == LongCtrlState.pid
  assert step(lc, -0.2, v=0.2) == pytest.approx([-0.2]) and lc.long_control_state == LongCtrlState.pid


def test_a_stop_is_taken_from_the_wait_even_when_slowing_already(control):
  # Codex review 2026-12-24 R3: pid stayed on +0.02 while the car slowed by itself
  lc = control()
  after_the_gas(lc)
  step(lc, 0.02, v=0.29, a_ego=-0.6, frames=5)
  out = step(lc, 0.02, v=0.26, a_ego=-0.6, should_stop=True, frames=10)
  assert lc.long_control_state == LongCtrlState.stopping and max(out) < 0. and out[-1] < out[0]


def test_soft_hold_ends_the_wait(control, no_creep):
  lc = control()
  after_the_gas(lc)
  step(lc, -0.1)
  step(lc, -0.1, soft_hold=1, frames=3)
  assert step(lc, -0.1) == [1.0]  # a start from a stop, as before


@pytest.mark.parametrize('v', [0.4, 0.41, 5.0, 25.0])
@pytest.mark.parametrize('a_target', [-1.1, 0.05])
def test_control_taken_back_at_speed_is_as_before(control, v, a_target):
  # Codex review 2026-12-24 R3: the wait must not touch it (the one starting frame resets the gas/brake hysteresis)
  lc, other = control(), control('CHEVROLET_EQUINOX')
  for c in (lc, other):
    step(c, a_target, v=v, active=False, gas=True, frames=20)
  for _ in range(5):
    assert step(lc, a_target, v=v) == step(other, a_target, v=v)
    assert lc.long_control_state == other.long_control_state


@pytest.mark.parametrize('kw', [dict(car='CHEVROLET_EQUINOX'), dict(op_long=False)])
def test_other_cars_start_as_before(control, no_creep, kw):
  lc = control(**kw)
  after_the_gas(lc)
  assert step(lc, -0.1) == [1.0]
