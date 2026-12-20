"""Always Lateral (steering without an engagement) must judge steer_limited_by_safety like an engagement does.

It was judged only while selfdriveState was active, so through a whole lateral-only drive it kept the value of the
last engaged frame: True froze the torque integrator for the drive (Bolt 2efbab78, 2026-12-18 #71/#72), False never
froze it while the car side cut the torque (Bolt 9044720b).
"""
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.controls.lib.latcontrol_angle import STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.tests.test_lateral_startup_control import control_fixture

CONTROLSD = Path(__file__).parents[1] / 'controlsd.py'


def _controls_method(name):
  tree = ast.parse(CONTROLSD.read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  return tree, cls, next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _lat_curvature_saturation_accel(tree):
  node = next(n for n in tree.body if isinstance(n, ast.Assign) and
              any(isinstance(t, ast.Name) and t.id == 'LAT_CURVATURE_SATURATION_ACCEL' for t in n.targets))
  return ast.literal_eval(node.value)


def update_steer_limited():
  tree, _, fn = _controls_method('update_steer_limited')
  ns = {'car': car, 'STEER_ANGLE_SATURATION_THRESHOLD': STEER_ANGLE_SATURATION_THRESHOLD,
        'LAT_CURVATURE_SATURATION_ACCEL': _lat_curvature_saturation_accel(tree)}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), str(CONTROLSD), 'exec'), ns)
  return ns['update_steer_limited']


def controls(selfdrive_active, control_type='torque', meb=False, limited=False):
  cp = car.CarParams.new_message(steerControlType=control_type).as_reader()
  sm = {'selfdriveState': NS(active=selfdrive_active), 'carOutput': car.CarOutput.new_message()}
  return NS(sm=sm, CP=cp, is_vw_meb=meb, steer_limited_by_safety=limited)


def frame(lat_active, torque=0.0, angle=0.0, curvature=0.0):
  cc = car.CarControl.new_message(latActive=lat_active)
  cc.actuators.torque, cc.actuators.steeringAngleDeg, cc.actuators.curvature = torque, angle, curvature
  return cc


CS = NS(vEgo=20.0)


@pytest.mark.parametrize('stale', [False, True])
def test_lateral_only_judges_every_frame(stale):
  update = update_steer_limited()
  c = controls(selfdrive_active=False, limited=stale)
  c.sm['carOutput'].actuatorsOutput.torque = 0.30
  update(c, frame(True, torque=0.30), CS)
  assert c.steer_limited_by_safety is False   # delivered as asked
  update(c, frame(True, torque=0.35), CS)
  assert c.steer_limited_by_safety is True    # the car side cut 0.05 of it
  update(c, frame(True, torque=0.305), CS)
  assert c.steer_limited_by_safety is False   # within 0.01 counts as delivered, as engaged


def test_engaged_judgement_is_unchanged():
  update = update_steer_limited()
  c = controls(selfdrive_active=True, limited=False)
  c.sm['carOutput'].actuatorsOutput.torque = 0.0
  update(c, frame(False, torque=0.2), CS)     # engaged, lateral not active (below the steer speed): judged as before
  assert c.steer_limited_by_safety is True
  update(c, frame(True, torque=0.0), CS)
  assert c.steer_limited_by_safety is False


@pytest.mark.parametrize('stale', [False, True])
def test_no_lateral_and_no_engagement_keeps_the_value(stale):
  # Neither steering nor engaged: the controller is off and reset, so the value is left alone as before.
  update = update_steer_limited()
  c = controls(selfdrive_active=False, limited=stale)
  c.sm['carOutput'].actuatorsOutput.torque = 0.0
  update(c, frame(False, torque=0.5), CS)
  assert c.steer_limited_by_safety is stale


def test_lateral_only_angle_and_meb_branches():
  update = update_steer_limited()
  c = controls(selfdrive_active=False, control_type='angle', limited=True)
  c.sm['carOutput'].actuatorsOutput.steeringAngleDeg = 10.0
  update(c, frame(True, angle=10.0), CS)
  assert c.steer_limited_by_safety is False
  update(c, frame(True, angle=10.0 + STEER_ANGLE_SATURATION_THRESHOLD + 0.5), CS)
  assert c.steer_limited_by_safety is True

  c = controls(selfdrive_active=False, control_type='angle', meb=True, limited=True)
  c.sm['carOutput'].actuatorsOutput.curvature = 0.001
  update(c, frame(True, curvature=0.001), CS)
  assert c.steer_limited_by_safety is False
  update(c, frame(True, curvature=0.001 + 0.2 / CS.vEgo ** 2), CS)   # 0.2 m/s^2 over the 0.1 bar
  assert c.steer_limited_by_safety is True


def test_publish_judges_through_the_method_only():
  _, _, publish = _controls_method('publish')
  calls = [n for n in ast.walk(publish) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
           and n.func.attr == 'update_steer_limited']
  assert len(calls) == 1
  assigned = [t for n in ast.walk(publish) if isinstance(n, ast.Assign) for t in n.targets
              if isinstance(t, ast.Attribute) and t.attr == 'steer_limited_by_safety']
  assert not assigned
  # Called on every publish: a statement of publish's own body, not under an `if` (an `if selfdriveState.active`
  # around it would bring the lateral-only freeze back), and no return before it.
  top = [i for i, s in enumerate(publish.body) if isinstance(s, ast.Expr) and s.value is calls[0]]
  assert len(top) == 1
  assert not any(isinstance(n, ast.Return) for s in publish.body[:top[0]] for n in ast.walk(s))


def _lateral_only_drive(judge, stale, cut=0.0, frames=60):
  """Run the production state_control and torque controller lateral-only (Always Lateral, not engaged) with a
  small steady error; carOutput delivers what was asked minus `cut`. Returns the integrator per frame."""
  control, step = control_fixture()
  sm = control.sm
  assert not sm['selfdriveState'].active and sm['carState'].alwaysLateral
  sm['carState'].vEgo = 20.0
  sm['carOutput'] = car.CarOutput.new_message()
  control.lateral_startup.ready = True
  control.steer_limited_by_safety = stale
  update = update_steer_limited()
  i = []
  for _ in range(frames):
    control.desired_curvature = 0.0012   # just above the measured 0.0007: unsaturated, the integrator has work
    cc, _ = step()
    assert cc.latActive and abs(cc.actuators.torque) < 0.9
    sm['carOutput'].actuatorsOutput.torque = cc.actuators.torque - cut
    if judge:
      update(control, cc, sm['carState'])
    i.append(control.LaC.pid.i)
  return i


def test_stale_true_no_longer_freezes_the_integrator_for_the_drive():
  before = _lateral_only_drive(judge=False, stale=True)
  assert max(before) == min(before)          # the old gate: frozen for good
  after = _lateral_only_drive(judge=True, stale=True)
  assert abs(after[-1] - after[1]) > 1e-4    # moves from the first judged frame on


def test_stale_false_now_freezes_while_the_car_side_cuts_the_torque():
  before = _lateral_only_drive(judge=False, stale=False, cut=0.05)
  assert abs(before[-1] - before[0]) > 1e-4  # the old gate: integrates through the cut
  after = _lateral_only_drive(judge=True, stale=False, cut=0.05)
  assert max(after[1:]) == min(after[1:])    # frozen from the first judged frame on
