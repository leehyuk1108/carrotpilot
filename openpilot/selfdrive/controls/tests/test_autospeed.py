"""ExperimentalAutospeed (openpilot 1.0 CurveSpeed and AccelBoost) and where the planner applies it.

The planner part runs the statements of LongitudinalPlanner.update around the model's acceleration without the
native MPC, as test_bolt_low_speed_brake_planner.py does."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib import autospeed as asp

LIB = Path(__file__).resolve().parents[1] / 'lib'
T = [10 * (i / 32) ** 2 for i in range(33)]  # ModelConstants.T_IDXS
P = log.LongitudinalPersonality


def model(v=20., yaw_rate=0., curve_from=None, plan_speed=None):
  """A model path at speed v; yaw_rate from time curve_from on; plan_speed the path's average speed (default v)."""
  yaw = [yaw_rate if curve_from is not None and t >= curve_from else 0. for t in T]
  speed = v if plan_speed is None else plan_speed
  return SimpleNamespace(position=SimpleNamespace(t=T, x=[speed * t for t in T]), velocity=SimpleNamespace(x=[v] * len(T)),
                         orientationRate=SimpleNamespace(z=yaw))


def test_curve_speed_eases_in_and_out_at_its_jerk():
  cs = asp.CurveSpeed(.05)
  assert cs.update(model(), 0.) == 0.
  curvy = model(v=20., yaw_rate=.15, curve_from=3.)  # 3 m/s^2 at 3 s
  offsets = [cs.update(curvy, 0.) for _ in range(30)]
  assert offsets[0] == pytest.approx(-.025)
  assert offsets[19] == pytest.approx(-.5) and offsets[-1] == pytest.approx(-.5)
  assert np.all(np.diff(offsets) >= -.025 - 1e-9)
  back = [cs.update(model(), 0.) for _ in range(20)]
  assert back[0] == pytest.approx(-.475) and back[-1] == pytest.approx(0.)


def test_curve_speed_ignores_far_or_gentle_curves_and_counts_roll():
  cs = asp.CurveSpeed(.05)
  assert cs.update(model(v=20., yaw_rate=.15, curve_from=6.), 0.) == 0.  # beyond the 6 s look-ahead
  assert cs.update(model(v=20., yaw_rate=.1, curve_from=0.), 0.) == 0.  # 2 m/s^2
  # 2 m/s^2 from the path plus a bank the other way: 2 + 9.81 * 0.1 = 2.98
  assert cs.update(model(v=20., yaw_rate=.1, curve_from=0.), -.1) == pytest.approx(-.025)


@pytest.mark.parametrize('personality', [P.relaxed, P.moreRelaxed])
def test_relaxed_personalities_get_no_boost(personality):
  ab = asp.AccelBoost(.05)
  for _ in range(100):
    assert ab.update(personality, model(v=10., plan_speed=15.), 10., .8, 0.) == .8


@pytest.mark.parametrize('personality,bias,gain', [(P.standard, .15, .1), (P.aggressive, .3, .2)])
def test_boost_on_a_clear_road(personality, bias, gain):
  ab = asp.AccelBoost(.05)
  out = [ab.update(personality, model(v=10., plan_speed=12.), 10., .8, 0.) for _ in range(200)]
  assert out[-1] == pytest.approx(.8 + gain * .8 + bias, abs=1e-3)
  assert np.all(np.diff(out) >= -1e-12)  # comes in smoothly
  # braking is never boosted, only the bias stays
  assert ab.update(personality, model(v=10., plan_speed=12.), 10., -.6, 0.) == pytest.approx(-.6 + bias, abs=1e-3)


def test_boost_drops_at_once_for_a_curve_or_a_slower_plan():
  ab = asp.AccelBoost(.05)
  for _ in range(200):
    ab.update(P.standard, model(v=10., plan_speed=12.), 10., .5, 0.)
  assert ab.update(P.standard, model(v=10., plan_speed=12.), 10., .5, -.1) == .5  # slowing for a curve
  for _ in range(200):
    ab.update(P.standard, model(v=10., plan_speed=12.), 10., .5, 0.)
  slower = [ab.update(P.standard, model(v=10., plan_speed=9.), 10., .5, 0.) for _ in range(60)]
  assert slower[-1] == pytest.approx(.5, abs=1e-3)
  assert slower[0] < .5 + .05 + .15  # the bias went down with the plan, not over a second


def test_boost_without_a_plan_is_off():
  ab = asp.AccelBoost(.05)
  empty = SimpleNamespace(position=SimpleNamespace(t=[], x=[]))
  assert ab.update(P.aggressive, empty, 10., .5, 0.) == .5


def planner_section():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  update = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update')
  lo = next(i for i, n in enumerate(update.body) if isinstance(n, ast.Assign)
            and ast.unparse(n.targets[0]) == 'output_a_target_e2e')
  assert isinstance(update.body[lo + 1], ast.If) and 'autospeed_enabled' in ast.unparse(update.body[lo + 1].test)
  assert ast.unparse(update.body[lo + 2].targets[0]) == 'output_should_stop_e2e'
  return compile(ast.Module(body=update.body[lo:lo + 2], type_ignores=[]), str(LIB / 'longitudinal_planner.py'), 'exec')


class Recorder:
  def __init__(self):
    self.calls, self.resets = [], 0

  def update(self, *args):
    self.calls.append(args)
    return 42.

  def reset(self):
    self.resets += 1


@pytest.mark.parametrize('enabled,mode,reset_state,applied', [
  (False, 'acc', False, False), (False, 'blended', False, False), (True, 'acc', False, False),
  (True, 'blended', True, False), (True, 'blended', False, True)])
def test_planner_applies_it_only_in_blended_with_the_toggle(enabled, mode, reset_state, applied):
  rec = Recorder()
  m = model()
  m.action = SimpleNamespace(desiredAcceleration=.7)
  sm = {'modelV2': m, 'liveParameters': SimpleNamespace(roll=.01), 'selfdriveState': SimpleNamespace(personality=P.standard),
        'carState': SimpleNamespace(vEgo=12.)}
  state = SimpleNamespace(autospeed_enabled=enabled, mpc=SimpleNamespace(mode=mode), autospeed=rec)
  ns = {'self': state, 'sm': sm, 'reset_state': reset_state}
  exec(planner_section(), ns)
  assert ns['output_a_target_e2e'] == (42. if applied else .7)
  assert rec.calls == ([(m, .01, P.standard, 12., .7)] if applied else [])
  assert rec.resets == (0 if applied else 1)


def test_autospeed_combines_curve_offset_then_boost():
  a = asp.Autospeed(.05)
  curvy = model(v=20., yaw_rate=.15, curve_from=1., plan_speed=25.)
  out = a.update(curvy, 0., P.aggressive, 20., .4)
  assert out == pytest.approx(.4 - .025)  # the curve gates the boost off


def test_planner_reads_the_toggle_each_second():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  update = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update')
  block = update.body[1]
  assert isinstance(block, ast.If) and 'coasting_param_time' in ast.unparse(block.test)
  ns = {'LEAD2_PREDECEL_PARAM': 'Lead2Predecel', 'CUTIN_EARLY_PARAM': 'CutInEarlyBrake', 'AUTOSPEED_PARAM': asp.AUTOSPEED_PARAM,
        'coasting_percent': lambda v: v}
  for stored, enabled in ((1, True), (0, False)):
    reads = []
    self = SimpleNamespace(coasting_param_time=1.0, lead2_predecel_supported=False, cutin_early_supported=False,
                           params=SimpleNamespace(get_int=lambda k, s=stored, r=reads: r.append(k) or (s if k == asp.AUTOSPEED_PARAM else 0)))
    exec(compile(ast.Module(body=[block], type_ignores=[]), 'planner', 'exec'), ns | {'self': self})
    assert self.autospeed_enabled is enabled
    assert asp.AUTOSPEED_PARAM in reads
