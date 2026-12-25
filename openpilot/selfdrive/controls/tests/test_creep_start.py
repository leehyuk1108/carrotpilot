"""GM engine cars start with the brake off first, the gas once the car rolls and the lead leaves (creep_start.py)."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.creep_start import (
  CONFIRM_TIME, CREEP_MAX_SPEED, FAR_GAP, LEAD_GAP, LEAD_LEAVING_SPEED, NO_LEAD_CONFIRM_TIME, NO_ROLL_TIME, RAMP_RATE,
  RAMP_START, UPHILL_PITCH, creep_start_supported)
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

VALUES = {'StoppingAccel': -50., 'LongTuningKpV': 0., 'LongTuningKiV': 0., 'LongTuningKf': 100.}
NEAR = dict(d=5.5, vl=1.0)
LEAVING = dict(d=6.5, vl=LEAD_LEAVING_SPEED)


def frames(seconds):
  return int(round(seconds / DT_CTRL))


@pytest.fixture
def control(monkeypatch):
  monkeypatch.setattr(longcontrol, 'Params', lambda: NS(get_float=lambda key: VALUES.get(key, 0.), get_bool=lambda key: False))

  def make(car='CHEVROLET_TRAVERSE', op_long=True, ki=0.):
    CP = NS(brand='gm', carFingerprint=car, openpilotLongitudinalControl=op_long, flags=0, startingState=True, startAccel=1.0,
            vEgoStarting=0.4, stopAccel=-0.5, stoppingDecelRate=2.0, enableGasInterceptorDEPRECATED=False,
            longitudinalTuning=NS(kpBP=[0.], kpV=[0.], kiBP=[0.], kiV=[ki], kf=1.))
    return LongControl(CP)
  return make


def step(lc, a_target=1.2, *, v=0., n=1, active=True, stop=False, gas=False, brake=False, lead=True, d=5.5, vl=1.0, pitch=0., soft_hold=0):
  cs = NS(vEgo=v, aEgo=0., brakePressed=brake, gasPressed=gas, softHoldActive=soft_hold, standstill=abs(v) < 0.09,
          cruiseState=NS(standstill=False, enabled=True), carrotCruise=0, vCruise=40.)
  plan = NS(aTarget=a_target, vTargetNow=v, jTargetNow=0., shouldStop=stop, hasLead=lead, fcw=False,
            longitudinalPlanSource='lead0', cruiseCoastingTarget=0., cruiseCoastingPercent=0, cruiseTarget=40.)
  radar = NS(leadOne=NS(status=lead, dRel=d if lead else 0., vLead=vl if lead else 0.), leadTwo=NS(status=False))
  return [float(lc.update(active, cs, plan, (-3.5, 2.0), 0.01, radar, pitch)[0]) for _ in range(n)]


def stopped(lc):
  step(lc, 0., v=0.2, stop=True, n=60)
  step(lc, 0., stop=True, n=100)
  assert lc.long_control_state == LongCtrlState.stopping
  return lc


def test_the_brake_leaves_first_and_a_small_hop_needs_no_gas(control):
  lc = stopped(control())
  assert step(lc, n=frames(1.0), **NEAR) == [0.] * frames(1.0)
  assert lc.long_control_state == LongCtrlState.starting
  for v in (0.1, 0.36, 0.75, 1.2, 1.4):  # the log's creep, through starting into pid
    assert step(lc, v=v, n=100, **NEAR) == [0.] * 100
  assert lc.long_control_state == LongCtrlState.pid
  assert step(lc, -0.4, v=1.2, n=5, **NEAR) == pytest.approx([-0.4] * 5)  # the plan still brakes
  step(lc, -0.4, v=0.1, stop=True, n=5, **NEAR)
  assert lc.long_control_state == LongCtrlState.stopping


def test_the_gas_comes_after_the_wheels_when_the_lead_leaves(control):
  lc = stopped(control())
  assert step(lc, n=frames(1.0), **LEAVING) == [0.] * frames(1.0)  # leaving already, but the car does not roll yet
  out = step(lc, 1.6, v=0.2, n=60, **LEAVING)
  assert out[0] == pytest.approx(RAMP_START)
  assert out[10] == pytest.approx(RAMP_START + 10 * RAMP_RATE * DT_CTRL)
  assert np.max(np.diff(out)) <= RAMP_RATE * DT_CTRL + 1e-6 and max(out) <= 1.0  # CP.startAccel still bounds the start
  out = step(lc, 1.6, v=0.5, n=200, **LEAVING)
  assert lc.long_control_state == LongCtrlState.pid and out[-1] == pytest.approx(1.6)
  assert lc.creep_start.phase is None and step(lc, 1.9, v=3., **LEAVING) == pytest.approx([1.9])


def test_the_plan_decides_below_the_ramp(control):
  lc = stopped(control())
  step(lc, n=frames(1.0), **LEAVING)
  assert step(lc, 0.2, v=0.5, n=50, **LEAVING) == pytest.approx([0.2] * 50)


@pytest.mark.parametrize('kw, gas', [
  (dict(d=5., vl=LEAD_LEAVING_SPEED - 0.1), False), (dict(d=5., vl=LEAD_LEAVING_SPEED), True),
  (dict(d=LEAD_GAP - 0.1, vl=2.), False), (dict(d=LEAD_GAP, vl=1.), True), (dict(d=LEAD_GAP + 3., vl=0.), False),
  (dict(d=FAR_GAP, vl=0.), True), (dict(lead=False), True)])
def test_what_calls_for_the_gas(control, kw, gas):
  lc = stopped(control())
  out = step(lc, v=0.3, n=frames(1.0), **kw)
  assert (max(out) > 0.) == gas


def test_a_moment_of_a_fast_or_missing_lead_is_no_departure(control):
  lc = stopped(control())
  step(lc, v=0.3, n=50, **NEAR)
  for _ in range(5):
    out = step(lc, v=0.3, n=frames(CONFIRM_TIME) - 1, **LEAVING) + step(lc, v=0.3, n=5, **NEAR)
    out += step(lc, v=0.3, n=frames(NO_LEAD_CONFIRM_TIME) - 1, lead=False) + step(lc, v=0.3, n=5, **NEAR)
    assert max(out) == 0.
  assert step(lc, v=0.3, n=frames(NO_LEAD_CONFIRM_TIME), lead=False)[-1] == pytest.approx(RAMP_START)


def test_uphill_starts_as_before(control):
  lc = stopped(control())
  assert step(lc, n=20, pitch=UPHILL_PITCH + 0.005, **NEAR) == [1.0] * 20


@pytest.mark.parametrize('pitch', [-0.05, 0., UPHILL_PITCH, float('nan')])
def test_level_downhill_or_unknown_pitch_creeps(control, pitch):
  lc = stopped(control())
  assert step(lc, n=20, pitch=pitch, **NEAR) == [0.] * 20


def test_a_creep_that_does_not_roll_gets_the_gas(control):
  lc = stopped(control())
  out = step(lc, n=frames(NO_ROLL_TIME) + 60, **NEAR)
  assert max(out[:frames(NO_ROLL_TIME) - 1]) == 0. and out[-1] == 1.0


def test_a_start_that_waits_on_the_brake_has_not_begun_to_creep(control):
  """START_PLAN_MIN_ACCEL: engaged standing, the plan still brakes behind the lead. Its wait is no failed creep."""
  lc = control()
  step(lc, active=False, n=10)
  assert step(lc, -0.3, n=400, **NEAR) == pytest.approx([-0.3] * 400) and lc.long_control_state == LongCtrlState.starting
  out = step(lc, 0.3, n=frames(NO_ROLL_TIME) + 1, **NEAR)
  assert out[:-2] == [0.] * (frames(NO_ROLL_TIME) - 1) and out[-1] > 0.


def test_a_car_without_a_starting_state_creeps_too(control):
  lc = control('CHEVROLET_EQUINOX')
  lc.CP.startingState = False
  stopped(lc)
  assert step(lc, n=50, **NEAR) == [0.] * 50 and lc.long_control_state == LongCtrlState.pid
  assert step(lc, v=0.3, n=60, **LEAVING)[-1] > 0.


def test_rolling_back_gets_the_gas_at_once(control):
  lc = stopped(control())
  assert step(lc, n=10, **NEAR) == [0.] * 10
  assert step(lc, v=-0.12, **NEAR) == pytest.approx([RAMP_START])


def test_a_road_running_down_is_left_to_the_plan(control):
  lc = stopped(control())
  assert step(lc, v=1.5, n=50, **NEAR) == [0.] * 50
  assert step(lc, 0.3, v=CREEP_MAX_SPEED, n=2, **NEAR) == pytest.approx([0.3] * 2)


def test_control_at_a_standstill_starts_the_same_way(control):
  """RES while standing with the lead gone already (0000034e 14:25, 2026-12-25)."""
  lc = control()
  step(lc, active=False, n=10)
  assert step(lc, n=50, **LEAVING) == [0.] * 50 and lc.long_control_state == LongCtrlState.starting
  assert step(lc, v=0.2, **LEAVING) == pytest.approx([RAMP_START])


def test_the_drivers_gas_ends_the_creep(control):
  lc = stopped(control())
  step(lc, v=0.6, n=20, **NEAR)
  step(lc, v=0.8, active=False, gas=True, n=20, **NEAR)
  assert step(lc, 0.8, v=2.0, n=3, **NEAR)[1:] == pytest.approx([0.8] * 2)  # at speed: the plan at once


def test_each_start_creeps_and_a_stop_forgets_the_last(control):
  lc = stopped(control())
  step(lc, v=0.3, n=60, **LEAVING)
  assert lc.creep_start.phase == 'ramp'
  stopped(lc)
  assert lc.creep_start.phase is None and step(lc, n=20, **NEAR) == [0.] * 20
  assert step(lc, soft_hold=1, n=2)[-1] < 0. and lc.creep_start.phase is None


def test_the_integral_does_not_wind_up_while_held_back(control):
  lc = stopped(control(ki=1.))
  step(lc, v=0.5, n=200, **NEAR)
  assert lc.long_control_state == LongCtrlState.pid and lc.pid.i == 0.


@pytest.mark.parametrize('car, op_long, creeps', [
  ('CHEVROLET_TRAVERSE', True, True), ('CHEVROLET_TRAILBLAZER', True, True), ('CHEVROLET_EQUINOX', True, True),
  ('CHEVROLET_SILVERADO', True, True), ('CHEVROLET_MALIBU', True, True), ('CHEVROLET_TRAVERSE', False, False),
  ('CHEVROLET_BOLT_EUV', True, False), ('CHEVROLET_BOLT_ACC_PEDAL', True, False), ('CHEVROLET_VOLT', True, False),
  ('CHEVROLET_VOLT_2019', True, False), ('CHEVROLET_BOLT_CC', True, False), ('CHEVROLET_EQUINOX_CC', True, False),
  ('HYUNDAI_SANTAFE', True, False)])
def test_only_gm_engine_cars_with_their_own_acc(car, op_long, creeps):
  assert creep_start_supported(NS(carFingerprint=car, openpilotLongitudinalControl=op_long)) == creeps


@pytest.mark.parametrize('car', ['CHEVROLET_BOLT_EUV', 'CHEVROLET_VOLT'])
def test_electric_cars_start_as_before(control, car):
  lc = control(car)
  assert lc.creep_start is None
  stopped(lc)
  assert min(step(lc, n=20, d=9., vl=3.)) > 0.


def test_controlsd_gives_the_calibrated_pitch():
  source = (Path(longcontrol.__file__).resolve().parents[1] / 'controlsd.py').read_text(encoding='utf-8')
  call = next(n for n in ast.walk(ast.parse(source)) if isinstance(n, ast.Call) and ast.unparse(n.func) == 'self.LoC.update')
  assert ast.unparse(call.args[-1]) == 'pitch'
  assert "pitch = 0. if self.calibrated_pose is None else float(self.calibrated_pose.orientation.xyz[1])" in source
