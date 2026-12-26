"""GM engine cars start with the brake off first, the gas once the lead leaves (creep_start.py)."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.creep_start import (
  CAMERA_CONFIRM_TIME, CATCH_TIME, CONFIRM_TIME, FAR_GAP, GAS_AFTER_BRAKE, LEAD_GAP, LEAD_LEAVING_SPEED, LEAD_SLOW_SPEED,
  NO_LEAD_CLEAR_TIME, NO_LEAD_CONFIRM_TIME, NO_ROLL_TIME, RAMP_BACK, RAMP_RATE, RAMP_START, ROLLING_SPEED, UPHILL_PITCH, creep_start_supported)
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

VALUES = {'StoppingAccel': -50., 'LongTuningKpV': 0., 'LongTuningKiV': 0., 'LongTuningKf': 100.}
NEAR = dict(d=5.5, vl=0.8)
LEAVING = dict(d=6.5, vl=LEAD_LEAVING_SPEED)


def frames(seconds):
  return int(round(seconds / DT_CTRL))


@pytest.fixture
def control(monkeypatch):
  monkeypatch.setattr(longcontrol, 'Params', lambda: NS(get_float=lambda key: VALUES.get(key, 0.), get_bool=lambda key: False))

  def make(car='CHEVROLET_TRAVERSE', op_long=True, ki=0., kp=0.):
    CP = NS(brand='gm', carFingerprint=car, openpilotLongitudinalControl=op_long, flags=0, startingState=True, startAccel=1.0,
            vEgoStarting=0.4, stopAccel=-0.5, stoppingDecelRate=2.0, enableGasInterceptorDEPRECATED=False,
            longitudinalTuning=NS(kpBP=[0.], kpV=[0.], kiBP=[0.], kiV=[ki], kf=1.))
    monkeypatch.setitem(VALUES, 'LongTuningKpV', kp * 100.)
    return LongControl(CP)
  return make


def step(lc, a_target=1.2, *, v=0., raw=None, v_target=None, n=1, active=True, stop=False, gas=False, brake=False, lead=True, d=5.5, vl=1.0,
         pitch=0., soft_hold=0, a_ego=0., measured=True):
  cs = NS(vEgo=v, vEgoRaw=v if raw is None else raw, aEgo=a_ego, brakePressed=brake, gasPressed=gas, softHoldActive=soft_hold, standstill=abs(v) < 0.09,
          cruiseState=NS(standstill=False, enabled=True), carrotCruise=0, vCruise=40.)
  plan = NS(aTarget=a_target, vTargetNow=v if v_target is None else v_target, jTargetNow=0., shouldStop=stop, hasLead=lead, fcw=False,
            longitudinalPlanSource='lead0', cruiseCoastingTarget=0., cruiseCoastingPercent=0, cruiseTarget=40.)
  radar = NS(leadOne=NS(status=lead, radar=lead and measured, dRel=d if lead else 0., vLead=vl if lead else 0.), leadTwo=NS(status=False))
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
  for v, seconds in ((0.1, 0.3), (0.36, 1.), (0.75, 1.), (1.2, 1.), (1.4, 1.)):  # the log's creep, through starting into pid
    assert step(lc, v=v, n=frames(seconds), **NEAR) == [0.] * frames(seconds)
  assert lc.long_control_state == LongCtrlState.pid
  assert step(lc, -0.4, v=1.2, n=5, **NEAR) == pytest.approx([-0.4] * 5)  # the plan still brakes
  step(lc, -0.4, v=0.1, stop=True, n=5, **NEAR)
  assert lc.long_control_state == LongCtrlState.stopping


def test_the_gas_follows_the_brake_when_the_lead_leaves(control):
  """User report 2026-12-26: it waited for the wheels, 1.4-2.4 s after the lead had moved off."""
  lc = stopped(control())
  out = step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 60, **LEAVING)
  assert out[:frames(GAS_AFTER_BRAKE) - 1] == [0.] * (frames(GAS_AFTER_BRAKE) - 1)  # the brake first
  out = out[frames(GAS_AFTER_BRAKE) - 1:]
  assert out[0] == pytest.approx(RAMP_START)
  assert out[5] == pytest.approx(RAMP_START + 5 * RAMP_RATE * DT_CTRL)
  assert np.max(np.diff(out)) <= RAMP_RATE * DT_CTRL + 1e-6 and max(out) <= 1.0  # CP.startAccel still bounds the start
  out = step(lc, 1.6, v=0.5, n=200, **LEAVING)
  assert lc.long_control_state == LongCtrlState.pid and out[-1] == pytest.approx(1.6)
  step(lc, 1.6, v=3., **LEAVING)
  assert not lc.creep_start.active and step(lc, 1.9, v=3., **LEAVING) == pytest.approx([1.9])


def test_a_lead_only_the_camera_sees_leaves_for_longer(control):
  """Codex 2026-12-26: 0.45 s of an estimate 2 m/s off, of a car that stood, pressed the pedal with standing wheels."""
  lc = stopped(control())
  camera = dict(LEAVING, measured=False)
  for _ in range(2):
    assert max(step(lc, 1.6, n=frames(0.45), **camera)) == 0.
    step(lc, 0.16, n=5, d=6., vl=0.)
  out = step(lc, 1.6, n=frames(CAMERA_CONFIRM_TIME) + 5, **camera)
  assert out[frames(CAMERA_CONFIRM_TIME) - 2] == 0. and out[frames(CAMERA_CONFIRM_TIME) - 1] >= RAMP_START
  lc = stopped(control())  # Codex 2026-12-26: nor does one frame of the radar make the camera's 0.4 s its own
  assert max(step(lc, 1.6, n=frames(0.4), **camera) + step(lc, 1.6, n=5, d=15.5, vl=0.) + step(lc, 1.6, n=20, d=7., vl=0., measured=False)) == 0.
  assert max(step(lc, 1.6, n=5, **camera) + step(lc, 1.6, n=frames(CONFIRM_TIME) - 1, **LEAVING)) == 0. and step(lc, 1.6, n=2, **LEAVING)[-1] > 0.
  lc = stopped(control())  # with the wheels turning as before
  assert step(lc, 1.6, v=0.3, n=frames(CONFIRM_TIME) + 5, **camera)[-1] >= RAMP_START


def test_a_lead_that_only_moves_on_gets_no_gas_before_the_car_rolls(control):
  """A hop of a few metres in the queue: 1.2 m/s for 0.7 s pressed the pedal with standing wheels (Codex 2026-12-26)."""
  lc = stopped(control())
  assert max(step(lc, 0.16, n=frames(1.5), d=5.5, vl=LEAD_LEAVING_SPEED - 0.1)) == 0.
  assert max(step(lc, 0.16, v=0.3, n=frames(1.5), d=5.5, vl=LEAD_LEAVING_SPEED - 0.1)) == 0.  # nor while it creeps along


def test_a_lead_that_is_slow_again_gets_the_least_gas(control):
  lc = stopped(control())
  step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 30, **LEAVING)
  out = step(lc, 1.6, v=0.3, n=100, d=5.8, vl=LEAD_LEAVING_SPEED - 0.3)
  assert out[-1] == pytest.approx(RAMP_START) and np.max(np.diff(out)) <= 1e-6
  assert np.min(np.diff(out)) >= -RAMP_BACK * DT_CTRL - 1e-6
  assert step(lc, 1.6, v=0.4, n=60, **LEAVING)[-1] == pytest.approx(1.0)
  assert step(lc, v=0.4, n=20, d=5.8, vl=LEAD_SLOW_SPEED - 0.1) == [0.] * 20  # it stops


def test_a_start_that_ends_behind_a_slow_lead_leaves_the_least_gas(control):
  """Codex 2026-12-26: the start was over at 0.6 m/s with the lead slow again, and 0.6 became the plan's 1.1."""
  lc = stopped(control())
  step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 60, **LEAVING)
  slow = dict(d=6., vl=LEAD_LEAVING_SPEED - 0.3)
  step(lc, 0.55, v=0.5, n=100, **slow)
  out = step(lc, 0.55, v=0.7, n=10, **slow)
  assert lc.creep_start.active and out == pytest.approx([0.55] * 10)
  assert step(lc, 1.1, v=0.8, n=300, **slow)[1:] == pytest.approx([RAMP_START] * 299)
  assert step(lc, -0.3, v=0.8, n=5, **slow) == pytest.approx([-0.3] * 5)
  assert step(lc, 1.1, v=0.8, n=50, **slow) == [0.] * 50  # after a brake the gas waits for the lead again, the car creeps
  out = step(lc, 1.1, v=0.8, n=200, **LEAVING)
  out = out[out.index(next(x for x in out if x > 0.)):]
  assert out[0] == pytest.approx(RAMP_START) and out[-1] == pytest.approx(1.1) and len(out) == 200 - frames(CONFIRM_TIME) + 1
  assert np.max(np.diff(out)) <= RAMP_RATE * DT_CTRL + 1e-6
  assert step(lc, 1.5, v=0.9, n=300, **slow) == pytest.approx([1.5] * 300)  # the start is over
  lc = stopped(control())
  step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 30, **LEAVING)
  out = step(lc, 1.6, v=0.7, n=300, **slow)  # from more than that it goes back slowly
  assert out[-1] == pytest.approx(RAMP_START) and np.min(np.diff(out)) >= -RAMP_BACK * DT_CTRL - 1e-6
  lc = stopped(control())
  step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 20, **LEAVING)
  step(lc, 1.6, v=0.3, n=120, **LEAVING)
  step(lc, 1.6, v=0.5, n=10, **slow)
  out = step(lc, 0.7, v=0.7, n=2, **slow) + step(lc, 1.6, v=0.8, n=200, **slow)  # also when it ends with more than that
  assert lc.creep_start.active and out[0] == pytest.approx(0.7) and out[-1] == pytest.approx(RAMP_START)
  assert np.min(np.diff(out)) >= -RAMP_BACK * DT_CTRL - 1e-6


def test_after_a_start_there_is_no_gas_behind_a_lead_that_stops(control):
  """Codex 2026-12-26: the speed error of +0.2 made +0.15 of a plan of -0.05, 7 m behind a car that had stopped."""
  def over():
    lc = stopped(control(kp=1.))
    step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 60, **LEAVING)
    slow = dict(d=6., vl=LEAD_LEAVING_SPEED - 0.3)
    step(lc, 0.55, v=0.5, n=100, **slow)
    step(lc, 0.55, v=0.7, n=10, **slow)
    return lc, slow
  lc, slow = over()
  assert max(step(lc, -0.05, v=0.65, v_target=0.85, n=25, **slow)) <= 0.  # the plan slows down
  assert max(step(lc, 0.3, v=0.65, n=25, d=6.9, vl=0.)) == 0.  # the lead stands
  assert step(lc, -0.3, v=0.65, n=10, d=6.9, vl=0.)[-1] == pytest.approx(-0.3) and max(step(lc, 0.3, v=0.65, n=25, d=6.9, vl=0.)) == 0.
  assert step(lc, 1.1, v=0.65, n=30, **LEAVING)[-1] >= RAMP_START
  for brake in (dict(a_target=-0.3), dict(a_target=1.1, v_target=-0.85)):  # of the plan, or of the speed error
    assert step(lc, v=0.65, n=1, **brake, **LEAVING)[-1] < 0.
    assert step(lc, 1.1, v=0.65, n=1, **LEAVING)[-1] < RAMP_START + 0.05  # after a brake it begins anew
    assert step(lc, 1.1, v=0.65, n=10, **LEAVING)[-1] > RAMP_START + 0.05
  assert step(lc, 1.1, v=0.65, n=200, **LEAVING)[-1] == pytest.approx(1.1)
  lc, slow = over()  # uphill it does not creep: a near lead does not take the gas away
  assert step(lc, 0.3, v=0.65, n=5, d=6.9, vl=0., pitch=0.08) == pytest.approx([0.3] * 5)


def behind_slow(control):
  lc = stopped(control(kp=1.))
  step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 60, **LEAVING)
  step(lc, 0.55, v=0.5, n=100, d=6., vl=LEAD_LEAVING_SPEED - 0.3)
  step(lc, 0.55, v=0.7, n=60, d=6., vl=LEAD_LEAVING_SPEED - 0.3)
  return lc


def test_behind_a_slow_lead_a_car_that_rolls_back_gets_the_gas(control):
  """Codex 2026-12-26: the start was over, and neither gas nor brake came while the wheels turned back for a second."""
  lc = behind_slow(control)
  for v in np.arange(0.65, -0.12, -0.005):
    step(lc, 0.16, v=max(v, 0.), raw=v, v_target=0.2, d=6.8, vl=0.2, pitch=0.009)
  assert step(lc, 0.16, v=0., raw=-0.12, v_target=0.2, n=30, d=6.8, vl=0.2, pitch=0.009)[-1] >= RAMP_START
  lc = behind_slow(control)  # and one that only stops, once the creep has not done for NO_ROLL_TIME
  step(lc, 0., v=0.3, n=10, d=6.8, vl=0.2)
  out = step(lc, 0.16, v=0., v_target=0.2, n=frames(NO_ROLL_TIME) + 5, d=6.8, vl=0.2)
  assert max(out[:frames(NO_ROLL_TIME) - 1]) == 0. and out[-1] > 0.


@pytest.mark.parametrize('vl', [0., 0.8])
def test_behind_a_slow_lead_a_dropout_gives_no_gas(control, vl):
  """Codex 2026-12-26: LongControl has the real radarState, and 0.1 s without the lead was 0.1 s of gas."""
  lc = behind_slow(control)
  out = []
  for _ in range(4):
    out += step(lc, 0.3, v=0.65, n=35, d=6.9, vl=vl) + step(lc, 0.3, v=0.65, n=10, lead=False)
  assert max(out) == 0.


@pytest.mark.parametrize('lost', [0.45, 0.49, 0.50, 0.73, 0.85, 1.7])
@pytest.mark.parametrize('plan', [-0.05, 0.3])
def test_a_lead_that_was_out_of_sight_is_back_and_stands(control, lost, plan):
  """Codex 2026-12-26: 0.5 s without the lead was a clear road, so the start was over, and the speed error of +0.2 made gas of a
  plan of -0.05 behind the car that stood there."""
  lc = behind_slow(control)
  step(lc, 0.3, v=0.65, n=35, d=6.9, vl=1.2)
  step(lc, 0.3, v=0.65, n=frames(lost), lead=False)
  assert lc.creep_start.active
  assert max(step(lc, plan, v=0.65, v_target=0.85, n=50, d=6.8, vl=0.)) <= 0.
  assert step(lc, 1.1, v=0.65, n=200, **LEAVING)[-1] == pytest.approx(1.1)
  step(lc, 1.1, v=0.8, n=2, **LEAVING)
  assert not lc.creep_start.active


def test_a_road_that_stays_empty_ends_the_start(control):
  lc = behind_slow(control)
  step(lc, 1.1, v=0.7, n=frames(NO_LEAD_CLEAR_TIME) - 1, lead=False)
  assert lc.creep_start.active and step(lc, 1.1, v=0.8, n=2, lead=False)[-1] == pytest.approx(1.1) and not lc.creep_start.active


def test_a_trace_of_brake_begins_the_time_without_it_anew(control):
  """Codex 2026-12-26: 0.3 s without brake, 0.1 s of -0.04, and the pedal came with the very frame that let it go."""
  lc = stopped(control())
  step(lc, 0., n=30, **LEAVING)
  step(lc, -0.04, n=10, **LEAVING)
  out = step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 20, **LEAVING)
  assert max(out[:frames(GAS_AFTER_BRAKE) - 1]) == 0. and out[-1] > 0.


def test_a_start_that_ends_uphill_keeps_its_gas_behind_a_slow_lead(control):
  lc = stopped(control())
  step(lc, 1.1, n=250, d=5.5, vl=0.5, pitch=0.08)
  step(lc, 1.1, v=0.5, n=10, d=6., vl=0.8, pitch=0.08)
  assert step(lc, 1.1, v=0.7, n=200, d=6., vl=0.8, pitch=0.08) == pytest.approx([1.1] * 200)
  assert not lc.creep_start.active


def test_a_trace_of_brake_is_not_the_brake_off(control):
  """Codex 2026-12-26: -0.04 for 0.4 s counted as a brake that had left, and the gas came in the next frame."""
  lc = stopped(control())
  assert step(lc, -0.04, n=frames(0.5), **LEAVING) == pytest.approx([-0.04] * frames(0.5))
  out = step(lc, 1.6, n=frames(GAS_AFTER_BRAKE) + 1, **LEAVING)
  assert out[:-2] == [0.] * (len(out) - 2) and out[-1] >= RAMP_START


def test_a_start_without_a_lead_waits_out_a_dropout(control):
  """First at the light: the road has been empty all along. A lead that has just dropped out is no empty road."""
  lc = control()
  step(lc, -0.5, v=0.2, stop=True, lead=False, n=frames(NO_LEAD_CLEAR_TIME))
  out = step(lc, n=frames(0.5), lead=False)
  assert out[frames(GAS_AFTER_BRAKE) - 2] == 0. and out[frames(GAS_AFTER_BRAKE)] >= RAMP_START
  lc = stopped(control())
  step(lc, stop=True, a_target=0., n=20, **NEAR)
  out = step(lc, n=frames(NO_ROLL_TIME) - 5, lead=False)
  assert max(out) == 0.


@pytest.mark.parametrize('v, state', [(0.32, LongCtrlState.starting), (0.75, LongCtrlState.pid)])
def test_a_plan_that_brakes_without_its_stop_gets_no_gas(control, v, state):
  """Codex review 2026-12-25 R1: starting asked for CP.startAccel whatever the plan wanted."""
  for before in (0, 10, 200):  # still creeping, in the ramp, past it
    lc = stopped(control())
    step(lc, n=frames(0.3), **LEAVING)
    step(lc, v=v, n=before, **LEAVING)
    assert step(lc, -0.3, v=v, n=40, **LEAVING) == pytest.approx([-0.3] * 40) and lc.long_control_state == state
    assert step(lc, 0.5, v=v, **NEAR)[0] <= (0. if before < 200 else 1.)


def test_pid_gives_no_gas_for_a_speed_error_while_the_plan_slows_down(control):
  """Codex review N2: plan -0.01, 0.15 m/s below its speed: pid asked for +0.14, and the pedal was pressed 21 times."""
  lc = stopped(control(kp=1.))
  step(lc, 0.6, v=0.6, n=20, **NEAR)
  assert lc.long_control_state == LongCtrlState.pid
  assert max(step(lc, -0.01, v=0.6, v_target=0.75, d=9., vl=2.8, n=200)) <= 0.
  assert max(step(lc, -0.1, v=0.6, v_target=1.0, d=9., vl=2.8, n=200)) <= 0.
  assert step(lc, 0.2, v=0.6, v_target=0.75, d=9., vl=2.8, n=30)[-1] == pytest.approx(0.35)


@pytest.mark.parametrize('from_stopping', [False, True])
@pytest.mark.parametrize('plan', [0., 0.05, float(np.float32(0.1))])
def test_a_plan_that_does_not_ask_to_go_gets_no_gas_however_long(control, from_stopping, plan):
  """Codex reviews N1, N8: the 1.8 s of the creep ran out behind a standing lead while the plan waited at 0 or 0.1."""
  lc = control()
  if from_stopping:
    stopped(lc)
  else:
    step(lc, active=False, n=10)
  assert step(lc, plan, d=4., vl=0., n=frames(4.)) == [0.] * frames(4.) and lc.long_control_state == LongCtrlState.starting
  out = step(lc, 0.18, d=4., vl=0.2, n=frames(NO_ROLL_TIME) + 1)  # and the creep begins when it asks
  assert max(out[:-2]) == 0. and out[-1] > 0.


def test_a_passing_touch_of_brake_does_not_start_the_time_over(control):
  """Codex review N7: -0.001 for 50 ms every 1.7 s, and neither gas nor tap ever came."""
  lc = stopped(control())
  out = []
  for _ in range(3):
    out += step(lc, 0.3, lead=False, n=165) + step(lc, -0.001, lead=False, n=5)
  assert max(out[:frames(NO_ROLL_TIME)]) == 0. and max(out) >= RAMP_START


@pytest.mark.parametrize('pitch', [0., 0.022])
def test_a_car_that_rolls_back_gets_the_gas_whatever_small_plan_it_has(control, pitch):
  """Codex review P1: the slope showed only after the brake had left, the plan stayed at 0.05, and nothing held the car."""
  lc = stopped(control())
  step(lc, 0.22, n=frames(0.4), pitch=min(pitch, 0.009), **NEAR)
  if not pitch:
    assert max(step(lc, 0.05, n=frames(1.2), pitch=pitch, **LEAVING)) == 0.
  out = step(lc, 0.05, v=-0.12, n=frames(0.5), pitch=pitch, **LEAVING)
  assert out[0] == pytest.approx(RAMP_START) and out[-1] == pytest.approx(1.0)
  assert step(lc, 0., v=-0.05, pitch=pitch, **LEAVING)[0] > 0.  # until it rolls forward again
  assert step(lc, -0.3, v=-0.12, pitch=pitch, **LEAVING) == pytest.approx([-0.3])  # a plan that brakes still brakes


def test_a_slope_that_shows_later_ends_the_creep(control):
  lc = stopped(control())
  assert max(step(lc, 0.22, n=frames(0.4), pitch=0.009, **NEAR)) == 0.
  out = step(lc, 0.05, n=frames(0.5), pitch=0.022, **NEAR)
  assert out[0] == pytest.approx(RAMP_START) and np.max(np.diff(out)) <= RAMP_RATE * DT_CTRL + 1e-6


def test_the_first_frame_of_a_start_that_already_rolls_back_has_gas(control):
  lc = stopped(control())
  assert step(lc, 0.05, v=-0.2, pitch=0.022, **NEAR)[0] > 0.


def test_a_dip_of_the_plan_never_ends_in_a_step_of_gas(control):
  """The ramp was over at 0.3 m/s, the plan dipped below 0.1, and the start's whole 1.0 came back at once."""
  lc = stopped(control())
  step(lc, 0.6, v=0.3, n=frames(1.5), **LEAVING)
  assert step(lc, 0.05, v=0.3, n=5, **LEAVING) == [0.] * 5
  out = step(lc, 0.6, v=0.3, n=40, **LEAVING)
  assert out[0] == pytest.approx(RAMP_START) and np.max(np.diff(out)) <= RAMP_RATE * DT_CTRL + 1e-6


def test_rolling_back_ends_the_wait_after_engaging_at_a_stop(control):
  """Codex review P2: engaged at a stop uphill, the plan of 0 had neither brake nor gas."""
  lc = control()
  step(lc, active=False, n=10)
  assert step(lc, 0.05, pitch=0.022, n=50, **NEAR) == pytest.approx([0.05] * 50)  # it waits for the plan
  assert step(lc, 0., v=-0.12, pitch=0.022, n=20, **NEAR)[-1] > RAMP_START


@pytest.mark.parametrize('plan', [0., 0.2])
def test_no_gas_for_a_stop_that_pid_still_holds(control, plan):
  """Codex reviews S1, T1: pid stays while the car slows harder than the stop asks 4 m behind the lead. The roll-back's gas
  pressed the pedal four times over shouldStop there, and without the gas nothing held the car for a second."""
  lc, queue = stopped(control(kp=1.)), dict(v_target=0., a_ego=-0.8, d=6., vl=0.6)
  step(lc, 0.22, v=0.45, n=20, **NEAR)
  assert lc.long_control_state == LongCtrlState.pid
  assert max(step(lc, plan, v=0.02, stop=True, n=20, **queue)) <= 0. and lc.long_control_state == LongCtrlState.pid
  out = step(lc, plan, v=-0.02, stop=True, n=30, **queue)  # the first frame of the wheels turning back
  assert lc.long_control_state == LongCtrlState.stopping and out[0] < 0. and out[-1] == pytest.approx(-0.5, abs=0.02)
  assert step(lc, plan, v=-0.12, **queue)[0] > 0.  # the plan lets go of the stop: the start's gas catches the car


def test_a_slope_seen_while_rolling_keeps_no_gas_behind_a_slow_lead(control):
  """Codex review S4: 40 ms over the slope's threshold, and the gas stayed when the lead slowed down again."""
  lc = stopped(control())
  assert step(lc, v=0.2, pitch=0.009, n=30, **LEAVING)[-1] > RAMP_START
  step(lc, v=0.3, pitch=0.011, n=4, **LEAVING)
  assert step(lc, v=0.35, pitch=0.009, n=10, d=6.8, vl=0.8) == [0.] * 10
  assert step(lc, v=0.35, pitch=0.022, n=10, d=6.8, vl=0.8) == [0.] * 10  # it rolls: the creep is enough
  assert step(lc, v=0.1, pitch=0.022, n=1, d=6.8, vl=0.8) == pytest.approx([RAMP_START])


def test_the_open_gas_never_steps(control):
  """Codex review S5: 0.18 behind a plan that eased off, and 0.5 in the next frame."""
  lc = stopped(control())
  out = step(lc, 0.22, v=0.2, n=30, **LEAVING) + step(lc, 0.18, v=0.45, n=8, **LEAVING) + step(lc, 0.55, v=0.46, n=60, **LEAVING)
  assert lc.long_control_state == LongCtrlState.pid and out[37] == pytest.approx(0.18) and out[-1] == pytest.approx(0.55)
  assert max(np.diff(out[next(i for i, u in enumerate(out) if u > 0.):])) <= RAMP_RATE * DT_CTRL + 1e-6


def test_the_swing_of_the_speed_filter_is_no_roll_back(control):
  """Codex review Q2: 3 m/s to a stop in a second, vEgo at -0.118 on standing wheels, and the pedal was pressed 25 times."""
  lc = control()
  step(lc, active=False, n=10)
  assert step(lc, 0., v=-0.118, raw=0., d=6., vl=0., n=5) + step(lc, 0., d=6., vl=0., n=300) == [0.] * 305


def test_rolling_back_in_pid_gets_the_start_s_gas(control):
  """Codex review Q4: pid had taken over at 0.45 m/s, and rolling back at 0.12 m/s asked for no more than 0.12."""
  lc = stopped(control(kp=1.))
  step(lc, 0.22, v=0.45, n=20, **NEAR)
  assert lc.long_control_state == LongCtrlState.pid
  step(lc, 0., v_target=0., pitch=0.022, n=100, **NEAR)
  out = step(lc, 0., v=-0.12, v_target=0., pitch=0.022, n=50, **NEAR)
  assert out[0] == pytest.approx(RAMP_START) and out[-1] == pytest.approx(1.0)
  assert step(lc, -0.3, v=-0.12, v_target=-0.2, pitch=0.022, **NEAR)[0] < 0.


def test_the_gas_never_steps_once_the_brake_has_left(control):
  """Codex review Q5: a slope that shows after 1.2 s of nothing, and a roll back out of the wait after engaging."""
  lc = stopped(control())
  assert step(lc, 0., pitch=0.009, n=frames(1.2), **LEAVING) == [0.] * frames(1.2)
  assert step(lc, 0., pitch=0.022, **LEAVING) == pytest.approx([RAMP_START])
  lc = control()
  step(lc, active=False, n=10)
  step(lc, 0.05, pitch=0.022, n=frames(1.6), **LEAVING)
  assert step(lc, 0., v=-0.12, pitch=0.022, **LEAVING) == pytest.approx([RAMP_START])


def test_a_stop_that_ends_while_the_car_rolls_back_catches_it_with_gas(control):
  """Codex review U1: the wheels at -0.095 m/s in the frame the stop ended were no roll-back, and neither the brake nor the
  gas held the car for 0.3 s and more."""
  lc, queue = stopped(control(kp=1.)), dict(v_target=0., a_ego=-0.8, d=6., vl=0.6)
  step(lc, 0.22, v=0.45, n=20, **NEAR)
  assert step(lc, 0., v=-0.12, stop=True, n=20, **queue)[-1] < 0. and lc.long_control_state == LongCtrlState.stopping
  step(lc, 0., v=-0.095, stop=True, n=5, **queue)
  assert step(lc, 0.22, v=-0.095, **queue)[0] >= RAMP_START
  lc = stopped(control(kp=1.))
  step(lc, 0.22, v=0.45, n=20, **NEAR)
  step(lc, 0., v=-0.12, stop=True, n=20, **queue)
  step(lc, 0., v=0., stop=True, n=5, **queue)  # the brake stopped it: a start like any other
  assert step(lc, 0.22, v=0., n=20, **queue) == [0.] * 20


def test_a_roll_back_that_has_ended_asks_for_no_gas(control):
  """Codex review V1: the last wheel still turned back in the frame of the engagement, the plan braked the standing car for
  0.9 s, and with a plan of 0 the pedal was pressed on level ground."""
  slow = dict(d=6., vl=0.6)
  lc = control(kp=1.)
  step(lc, active=False, v=-0.22, n=45, **slow)
  out = step(lc, -0.05, v=-0.054, n=2, **slow) + step(lc, -0.05, n=88, **slow)
  assert max(out) < 0. and step(lc, 0., n=300, **slow) == [0.] * 300
  lc = control(kp=1.)  # the plan asked for nothing from the start: the gas came, and ends when the car stands with it
  step(lc, active=False, v=-0.22, n=45, **slow)
  assert step(lc, 0., v=-0.054, n=2, **slow)[0] == pytest.approx(RAMP_START)
  out = step(lc, 0., n=300, **slow)
  assert min(out[:frames(CATCH_TIME) - 2]) >= RAMP_START and out[frames(CATCH_TIME):] == [0.] * (300 - frames(CATCH_TIME))
  assert step(lc, 0., v=-0.12, **slow) == pytest.approx([RAMP_START])  # it rolls back again after all


def test_a_brake_that_leaves_uphill_while_the_car_rolls_opens_no_gas(control):
  """Codex review T3: one frame of 1.0, and with it a press of the pedal."""
  lc = stopped(control())
  step(lc, 0.22, v=0.2, n=60, d=6.9, vl=0.6)
  assert step(lc, -0.18, v=0.2, pitch=0.022, n=20, d=6.9, vl=0.6)[-1] < 0.
  assert step(lc, 0.22, v=0.19, pitch=0.022, n=20, d=6.9, vl=0.6) == [0.] * 20


def test_a_car_that_has_rolled_waits_for_its_lead_again(control):
  """Codex review Q6: 0.16 s of a slope opened the gas, the car rolled and slowed, and after a dip of the plan the gas came
  back behind a lead at 0.3 m/s."""
  lc, queue = stopped(control()), dict(d=6., vl=0.3)
  step(lc, 0.22, pitch=0.009, n=frames(0.4), **queue)
  assert max(step(lc, 0.22, pitch=0.011, n=frames(0.16), **queue)) >= RAMP_START
  for v in (0.1, 0.23, 0.1, 0.04):
    step(lc, 0.22, v=v, pitch=0.008, n=frames(0.3), **queue)
  step(lc, 0.05, v=0.04, pitch=0.008, n=frames(0.2), **queue)
  assert max(step(lc, 0.2, v=0.04, pitch=0.008, n=frames(1.), **queue)) == 0.


def test_reversing_before_engaging_is_no_roll_back(control):
  lc = control()
  step(lc, v=-1.0, active=False, n=50)
  step(lc, active=False, n=2)
  assert step(lc, 0., d=4., vl=0., n=300) == [0.] * 300


def test_rolling_counts_while_the_plan_waits(control):
  """Codex review P3: the car rolled at up to 0.23 m/s on a plan of 0.05, and 1.36 s of standing before it still counted."""
  lc = stopped(control())
  queue = dict(d=6.2, vl=0.35)
  step(lc, 0.2, n=frames(1.36), **queue)
  step(lc, 0.05, v=0.23, n=20, **queue)
  step(lc, 0.05, v=0.04, n=20, **queue)
  assert max(step(lc, 0.2, v=0.04, n=frames(NO_ROLL_TIME) - 2, **queue)) == 0.


def test_the_gas_starts_low_again_after_the_plan_let_go_of_it(control):
  """Codex review P4: the ceiling rose through 1.2 s of a plan of 0.05, and the next request was the whole 1.0."""
  lc = stopped(control())
  step(lc, 0.6, v=0.2, n=frames(CONFIRM_TIME) + 1, d=6., vl=3.)
  assert lc.creep_start.gas_open
  assert max(step(lc, 0.05, v=0.2, n=frames(1.2), d=6., vl=3.)) == 0.
  assert max(step(lc, 0.22, v=0.2, n=100, d=5., vl=0.2)) == 0.  # the lead has stopped
  out = step(lc, 0.22, v=0.2, n=40, d=6., vl=3.)
  assert [x for x in out if x > 0.][0] == pytest.approx(RAMP_START) and np.max(np.diff(out)) <= RAMP_START + 1e-6


def test_the_float32_of_the_brake_limit_is_no_brake(control):
  """Codex review P7."""
  lc = stopped(control())
  step(lc, 0.3, lead=False, n=165)
  step(lc, float(np.float32(-0.05)), lead=False, n=5)
  assert max(step(lc, 0.3, lead=False, n=20)) >= RAMP_START


def test_uphill_keeps_its_gas_while_the_plan_is_small(control):
  """Without it the car would roll back; only a braking plan takes it away."""
  lc = stopped(control())
  assert step(lc, 0.05, pitch=0.03, n=20, **NEAR) == [1.0] * 20


def test_uphill_and_waiting_starts_brake_with_the_plan_too(control):
  lc = stopped(control())
  assert step(lc, pitch=0.03, **NEAR) == [1.0]
  assert step(lc, -0.2, pitch=0.03, n=3, **NEAR) == pytest.approx([-0.2] * 3)


def test_the_plan_decides_below_the_ramp(control):
  lc = stopped(control())
  step(lc, n=frames(1.0), **LEAVING)
  assert step(lc, 0.2, v=0.5, n=50, **LEAVING) == pytest.approx([0.2] * 50)


@pytest.mark.parametrize('kw, gas', [
  (dict(d=5., vl=LEAD_LEAVING_SPEED - 0.1), False), (dict(d=5., vl=LEAD_LEAVING_SPEED), True),
  (dict(d=LEAD_GAP, vl=1.), True), (dict(d=LEAD_GAP + 3., vl=0.), False),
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


def test_a_lead_lost_as_the_start_begins_is_no_clear_road(control):
  """Codex review R7: it was seen all through the stop and drops out for 50 ms on the first frames of the start."""
  lc = control()
  step(lc, -0.5, v=0.19, stop=True, n=60, **NEAR)
  assert max(step(lc, v=0.19, n=5, lead=False) + step(lc, v=0.19, n=100, **NEAR)) == 0.


@pytest.mark.parametrize('before', [1, 20])
def test_a_lead_that_slows_again_closes_the_gas(control, before):
  """Codex review R7: it looked like leaving for 0.2 s, and the gas went on with the car close and slow again."""
  lc = stopped(control())
  assert step(lc, v=0.3, n=frames(CONFIRM_TIME) - 1 + before, **LEAVING)[-1] >= RAMP_START
  assert step(lc, v=0.3, n=50, d=6., vl=LEAD_SLOW_SPEED - 0.1) == [0.] * 50
  assert step(lc, v=0.3, n=frames(CONFIRM_TIME), **LEAVING)[-1] == pytest.approx(RAMP_START)


def test_the_gas_stays_while_the_lead_is_between_slow_and_leaving(control):
  lc = stopped(control())
  step(lc, v=0.3, n=30, **LEAVING)
  before = step(lc, v=0.3, n=1, **LEAVING)[-1]
  out = step(lc, v=0.3, n=100, d=7., vl=LEAD_SLOW_SPEED)
  assert min(out) >= RAMP_START - 1e-9 and before > out[9] > before - 0.2  # back, but not at once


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


def test_time_already_rolled_is_no_failed_creep(control):
  """Codex review R6: 1.5 s after the brake left, a car that had rolled and slowed down again got the gas at once."""
  lc = stopped(control())
  step(lc, n=frames(1.0), **NEAR)
  step(lc, v=0.22, n=frames(0.8), **NEAR)
  out = step(lc, v=0.04, n=frames(NO_ROLL_TIME) + 1, **NEAR)
  assert max(out[:frames(NO_ROLL_TIME) - 1]) == 0. and out[-1] > 0.


@pytest.mark.parametrize('v', [0.03, 0.07, ROLLING_SPEED - 0.01])
def test_a_car_that_hardly_rolls_is_not_left_there(control, v):
  """Codex review R6: 0.05-0.15 m/s was neither rolling nor standing, and the gas never came."""
  lc = stopped(control())
  out = step(lc, 0.4, v=v, n=frames(NO_ROLL_TIME) + 60, lead=False)
  assert max(out[:frames(NO_ROLL_TIME) - 1]) == 0. and out[-1] > 0.
  assert min(step(lc, v=0.3, n=20, **NEAR)) > 0.  # and it is not taken away as soon as it rolls


def test_a_brake_in_between_begins_the_creep_again(control):
  """Codex review R5: the creep was over before the brake had left, and the gas came with the release."""
  lc = control()
  step(lc, v=0.25, active=False, lead=False, n=100)
  assert step(lc, -0.3, v=0.25, lead=False, n=frames(0.4)) == pytest.approx([-0.3] * frames(0.4))
  assert step(lc, -0.3, d=6., vl=0.3, n=frames(1.2)) == pytest.approx([-0.3] * frames(1.2))
  assert step(lc, 0.18, d=6., vl=0.3, n=frames(1.4)) == [0.] * frames(1.4)


def test_the_road_is_read_when_the_brake_leaves(control):
  """Codex review R15: the pitch of the first waiting frame decided, whatever it became."""
  for first, then, gas in ((0., 0.022, True), (0.022, 0., False)):
    lc = control()
    step(lc, active=False, n=10)
    assert step(lc, -0.35, pitch=first, n=100, **NEAR) == pytest.approx([-0.35] * 100)
    assert (step(lc, 0.3, pitch=then, **NEAR)[0] > 0.) == gas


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


def test_a_road_running_down_opens_no_gas_behind_a_near_lead(control):
  """Codex review R8: at 2.5 m/s the lead no longer counted."""
  lc = stopped(control())
  for v in (1.5, 2.5, 3.5):
    assert step(lc, 0.6, v=v, n=50, d=9., vl=0.9) == [0.] * 50
  assert step(lc, 0.6, v=3.5, n=frames(CONFIRM_TIME) + 40, **LEAVING)[-1] == pytest.approx(0.6)


def test_control_at_a_standstill_starts_the_same_way(control):
  """RES while standing with the lead gone already (0000034e 14:25, 2026-12-25)."""
  lc = control()
  step(lc, active=False, n=10)
  before = frames(GAS_AFTER_BRAKE) - 1
  assert step(lc, n=before, **LEAVING) == [0.] * before and lc.long_control_state == LongCtrlState.starting
  assert step(lc, **LEAVING) == pytest.approx([RAMP_START])


def test_the_drivers_gas_ends_the_creep(control):
  lc = stopped(control())
  step(lc, v=0.6, n=20, **NEAR)
  step(lc, v=0.8, active=False, gas=True, n=20, **NEAR)
  assert step(lc, 0.8, v=2.0, n=3, **NEAR)[1:] == pytest.approx([0.8] * 2)  # at speed: the plan at once


def test_each_start_creeps_and_a_stop_forgets_the_last(control):
  lc = stopped(control())
  step(lc, v=0.3, n=60, **LEAVING)
  assert lc.creep_start.gas_open
  stopped(lc)
  assert not lc.creep_start.active and step(lc, n=20, **NEAR) == [0.] * 20
  assert step(lc, soft_hold=1, n=2)[-1] < 0. and not lc.creep_start.active


def test_the_integral_does_not_wind_up_while_held_back(control):
  lc = stopped(control(ki=1.))
  step(lc, v=0.5, n=200, **NEAR)
  assert lc.long_control_state == LongCtrlState.pid and lc.pid.i == 0.


@pytest.mark.parametrize('car, op_long, creeps', [
  ('CHEVROLET_TRAVERSE', True, True), ('CHEVROLET_TRAILBLAZER', True, True), ('CHEVROLET_EQUINOX', True, True),
  ('CHEVROLET_SILVERADO', True, True), ('CHEVROLET_MALIBU', True, True), ('CHEVROLET_TRAVERSE', False, False),
  ('CADILLAC_CT6_ACC', True, True), ('CADILLAC_ESCALADE_ESV', True, True), ('CADILLAC_ESCALADE_ESV', False, False),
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
