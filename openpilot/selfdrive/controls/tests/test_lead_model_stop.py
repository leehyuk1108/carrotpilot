"""No gas behind a lead while the model already ends its path in a stop (lead_model_stop.py)."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import lead_model_stop
from openpilot.selfdrive.controls.lib.lead2_predecel import JERK, RELEASE_JERK, PredecelCap
from openpilot.selfdrive.controls.lib.lead_model_stop import (
  BEGIN_SPEED, BEGIN_TIME, BRAKE_SPEED, GAS_OFF_JERK, LOST_TIME, MAX_LEAD_DISTANCE, MIN_ACCEL, SPEED_MARGIN, LeadModelStop,
  lead_model_stop_supported)

DT = 0.05
WAIT = round(BEGIN_TIME / DT)


class Stop(LeadModelStop):
  t = 100.0

  def run(self, n=1, *, allowed=True, v=10.0, d=25.0, status=True, accel=-0.5, end=0.5, dt=DT):
    out = []
    for _ in range(n):
      self.t += dt
      lead = None if status is None else NS(status=status, dRel=d)
      out.append(self.update(allowed=allowed, v_ego=v, lead=lead, model_accel=accel, model_end_speed=end, now=self.t))
    return out


def begun(**kw):
  stop = Stop()
  out = stop.run(WAIT + 1, **kw)
  assert out[:WAIT] == [None] * WAIT and out[-1] is not None
  return stop


def test_it_asks_for_the_model_s_own_slowing_within_bounds():
  stop = begun()
  assert stop.run(accel=-0.4) == [-0.4]
  assert stop.run(accel=-1.5) == [MIN_ACCEL]  # a hard stop is the plan's
  assert stop.run(accel=-0.2, end=2.5) == [-0.2]


def test_below_the_brake_speed_it_only_keeps_the_gas_away():
  stop = begun()
  assert stop.run(v=BRAKE_SPEED - 0.1) == [0.0]
  assert stop.run(v=1.4) == [None] and not stop.active
  assert begun(v=BEGIN_SPEED).run(v=BEGIN_SPEED) == [0.0]  # also a stop first seen there (Codex 2026-12-26)


def test_a_car_that_slows_down_meanwhile_still_begins_it():
  """Codex 2026-12-26: seen at 2.05 m/s, and at 1.99 the 0.3 s began again, for good."""
  stop = Stop()
  assert stop.run(2, v=BEGIN_SPEED + 0.05) + stop.run(WAIT - 1, v=BEGIN_SPEED - 0.1) == [None] * WAIT + [0.0]
  stop, lost = Stop(), round(LOST_TIME / DT)
  out = stop.run(2, v=BEGIN_SPEED + 0.05) + stop.run(1, v=BEGIN_SPEED - 0.1, status=None) + stop.run(WAIT - 1, v=BEGIN_SPEED - 0.1)
  assert out == [None] * (WAIT + 1) + [0.0]  # an invalid message in between is no other answer
  stop = Stop()
  stop.run(WAIT - 1)
  assert stop.run(lost, status=None) + stop.run(WAIT) == [None] * (lost + WAIT - 1) + [-0.5]  # but not for long


@pytest.mark.parametrize('kw', [
  dict(accel=-0.2), dict(end=2.0), dict(d=MAX_LEAD_DISTANCE + 1), dict(status=False), dict(status=None), dict(v=BEGIN_SPEED - 0.1), dict(v=23.0),
  dict(allowed=False),
  dict(accel=math.nan), dict(end=math.nan), dict(d=math.nan), dict(v=math.nan)])
def test_what_does_not_begin_it(kw):
  assert Stop().run(60, **kw) == [None] * 60


def test_a_moment_of_a_stop_does_not_begin_it():
  stop = Stop()
  for _ in range(5):
    assert stop.run(WAIT - 1) + stop.run(1, end=8.0) == [None] * WAIT


@pytest.mark.parametrize('kw', [dict(end=6.0), dict(accel=0.1), dict(status=False), dict(status=None), dict(d=60.0)])
def test_it_bridges_a_moment_without_the_stop_and_ends_after(kw):
  stop = begun()
  lost = round(LOST_TIME / DT)
  assert stop.run(lost - 1, **kw) == [-0.5] * (lost - 1) and stop.run() == [-0.5]
  assert stop.run(lost, **kw) == [-0.5] * (lost - 1) + [None] and not stop.active


def test_a_pause_of_the_planner_starts_it_over():
  stop = begun()
  assert stop.run(dt=1.0) == [None] and stop.run(WAIT) == [None] * (WAIT - 1) + [-0.5]


def test_only_the_traverse_with_openpilot_longitudinal():
  assert lead_model_stop_supported(NS(carFingerprint='CHEVROLET_TRAVERSE', openpilotLongitudinalControl=True))
  assert not lead_model_stop_supported(NS(carFingerprint='CHEVROLET_TRAVERSE', openpilotLongitudinalControl=False))
  assert not lead_model_stop_supported(NS(carFingerprint='CHEVROLET_BOLT_EUV', openpilotLongitudinalControl=True))


# the planner's side of it, from its source: the compiled MPC is not there on every machine
def hook():
  path = Path(lead_model_stop.__file__).with_name('longitudinal_planner.py')
  node = next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n, ast.FunctionDef) and n.name == 'apply_lead_model_stop')
  ns = {'time': NS(monotonic=lambda: math.nan), 'GAS_OFF_JERK': GAS_OFF_JERK, 'PREDECEL_JERK': JERK, 'SPEED_MARGIN': SPEED_MARGIN}
  exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'), ns)
  return ns['apply_lead_model_stop']


class Planner:
  apply = hook()

  def __init__(self, supported=True, e2e=False, mode='acc'):
    self.lead_model_stop_supported, self.lead_model_stop, self.dt = supported, LeadModelStop(), DT
    self.lead_model_stop_cap, self.lead_model_stop_previous = PredecelCap(DT), None
    self.e2e_1p0, self.mpc = e2e, NS(mode=mode)
    self.coasting, self.coasting_target = NS(reset=lambda: None), 0.0
    self.t = 100.0

  def run(self, plan=0.4, *, should_stop=False, gas=False, brake=False, standstill=False, reset=False, valid=True, lane_change=False,
          slow=False, v=10.0, a_ego=0.0, accel=-0.5, end=0.5, d=25.0, points=33, v_target=10.02):
    self.t += DT
    self.output_a_target, self.output_should_stop, self.a_desired = plan, should_stop, plan
    self.output_v_target_now, self.output_j_target_now = v_target, 0.0
    sm = type('SM', (dict,), dict(valid={'radarState': valid, 'modelV2': True}, alive={'radarState': True, 'modelV2': True}))({
      'carState': NS(vEgo=v, aEgo=a_ego, gasPressed=gas, brakePressed=brake, standstill=standstill),
      'radarState': NS(leadOne=NS(status=True, dRel=d)),
      'modelV2': NS(action=NS(desiredAcceleration=accel), velocity=NS(x=[end] * points))})
    self.apply(sm, NS(lane_change_active=lane_change), reset, slow, now=self.t)
    self.lead_model_stop_previous = float(self.output_a_target)
    return self.output_a_target


def test_the_planner_takes_the_gas_away_and_brakes_gently():
  """0000035c 19:28:05: +0.44 behind a lead that sped up for 2 s, while the model asked for -0.5."""
  p = Planner()
  out = [p.run() for _ in range(WAIT + 40)]
  assert out[:WAIT] == [0.4] * WAIT and out[-1] == pytest.approx(-0.5) and out == sorted(out, reverse=True)
  assert out[WAIT + 2] <= 0.0  # the gas is gone 0.15 s later
  for a, b in zip(out, out[1:], strict=False):
    assert a - b <= (GAS_OFF_JERK if a > 0 else JERK) * DT + 1e-9
  assert p.a_desired == pytest.approx(-0.5) and p.output_v_target_now == pytest.approx(10.0 - 0.5 * 2 * DT - SPEED_MARGIN)
  assert p.output_j_target_now == pytest.approx(0.0)
  assert p.run(plan=-2.0) == -2.0 and p.a_desired == -2.0  # the plan's own braking goes through
  out = [p.run(end=9.0) for _ in range(80)]  # the light turned green
  assert out[-1] == 0.4 and max(b - a for a, b in zip(out[1:], out[2:], strict=False)) <= RELEASE_JERK * DT + 1e-9


@pytest.mark.parametrize('kw', [
  dict(gas=True), dict(brake=True), dict(standstill=True), dict(reset=True), dict(valid=False), dict(lane_change=True), dict(slow=True),
  dict(should_stop=True), dict(points=0)])
def test_the_planner_leaves_the_plan_alone(kw):
  p = Planner()
  assert {p.run(**kw) for _ in range(30)} == {0.4}


@pytest.mark.parametrize('kw', [dict(supported=False), dict(e2e=True), dict(mode='blended')])
def test_not_in_other_modes_or_cars(kw):
  p = Planner(**kw)
  assert {p.run() for _ in range(30)} == {0.4}


def test_the_drivers_gas_ends_it_at_once():
  p = Planner()
  for _ in range(40):
    p.run()
  assert p.run(gas=True) == 0.4 and p.run() == 0.4


def test_one_invalid_message_keeps_the_gas_away():
  """Codex 2026-12-26: the plan's +0.4 was back for 0.3 s."""
  p = Planner()
  for _ in range(WAIT + 40):
    p.run()
  assert [p.run(valid=False) for _ in range(round(LOST_TIME / DT) - 1)] == pytest.approx([-0.5] * (round(LOST_TIME / DT) - 1))
  assert p.run() == pytest.approx(-0.5)
  assert p.run(valid=False, slow=True) == pytest.approx(-0.5) and p.run() == pytest.approx(-0.5)  # with the slowdown it brings


@pytest.mark.parametrize('a_ego, slowing', [(0.0, 0.05), (-0.8, 0.8), (-3.0, 2.0), (0.5, 0.05)])
def test_the_speed_target_stays_below_the_car_until_the_next_plan(a_ego, slowing):
  """Codex 2026-12-26: the car had slowed below the target 40 ms later, and LongControl asked for gas."""
  p = Planner()
  for _ in range(WAIT + 10):
    p.run(plan=-0.05, v=4.1, v_target=4.3)
  p.run(plan=-0.05, v=4.1, v_target=4.3, a_ego=a_ego)
  assert p.output_v_target_now == pytest.approx(4.1 - slowing * 2 * DT - SPEED_MARGIN)
  for t in np.arange(0., DT + 0.01, 0.01):  # LongControl's frames until then
    assert p.output_v_target_now <= 4.1 + min(a_ego, 0.) * t


def test_a_plan_that_slows_down_by_itself_gets_no_gas_for_a_speed_error():
  """Codex 2026-12-26: plan -0.05 at 4.1 m/s with a speed target of 4.3, and LongControl asked for +0.15."""
  p = Planner()
  for _ in range(WAIT + 10):
    p.run(plan=-0.05, v=4.15, v_target=4.15)
  assert p.run(plan=-0.05, v=4.1, v_target=4.3) == -0.05 and p.output_v_target_now == pytest.approx(4.1 - 0.05 * 2 * DT - SPEED_MARGIN)
  p.run(plan=0.4, v=4.1, v_target=4.3)
  assert p.output_v_target_now <= 4.1
  p.run(plan=-0.05, v=4.1, v_target=3.9)
  assert p.output_v_target_now == 3.9  # one below the car stays
  for _ in range(40):
    p.run(plan=-0.05, v=4.1, v_target=4.3, end=9.0)
  assert p.output_v_target_now == 4.3  # and without the stop the plan's own target counts
