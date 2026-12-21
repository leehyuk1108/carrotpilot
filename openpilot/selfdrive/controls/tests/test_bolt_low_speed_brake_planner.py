"""BoltLowSpeedBrake EARLY in the production planner (user request 2026-12-04): the statements of
LongitudinalPlanner.__init__ and update that set it up and apply it, run without loading the native MPC (as
test_longitudinal_preview_release.py does). The pure functions and the CarController part are in
opendbc_repo/opendbc/car/gm/tests/test_bolt_low_speed_brake.py."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.gm import bolt_low_speed_brake as lsb

LIB = Path(__file__).resolve().parents[1] / 'lib'
TIMES = 10 * (np.arange(17) / 32) ** 2  # CONTROL_N_T_IDX
ACTION_T = .25  # LongActuatorDelay 0.2 s + DT_MDL


def planner_methods():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


def sets_bolt_attr(node):
  return isinstance(node, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr.startswith('bolt_')
                                              for t in node.targets)


def test_init_sets_up_only_on_the_bolt_camera_long():
  init = planner_methods()['__init__']
  body = [n for n in init.body if sets_bolt_attr(n)]
  assert len(body) == 3
  code = compile(ast.Module(body=body, type_ignores=[]), str(LIB / 'longitudinal_planner.py'), 'exec')
  for camera_long in (True, False):
    calls = []
    ns = {'self': SimpleNamespace(), 'CP': object(), 'BOLT_LOW_SPEED_BRAKE_DEFAULT': lsb.BOLT_LOW_SPEED_BRAKE_DEFAULT,
          'is_bolt_camera_long': lambda CP, c=camera_long, seen=calls: seen.append(CP) or c}
    exec(code, ns)
    assert ns['self'].bolt_camera_long is camera_long
    assert (ns['self'].bolt_low_speed_brake, ns['self'].bolt_low_speed_brake_count) == (2, 0)
    assert calls == [ns['CP']]


class Store:
  def __init__(self, value=None):
    self.value, self.reads = value, 0

  def get(self, key):
    assert key == lsb.BOLT_LOW_SPEED_BRAKE_PARAM
    self.reads += 1
    return self.value


@pytest.fixture
def planner_step():
  ns = {'np': np, 'DT_MDL': .05, 'BOLT_LOW_SPEED_BRAKE_EARLY': lsb.BOLT_LOW_SPEED_BRAKE_EARLY,
        'early_brake_target': lsb.early_brake_target, 'read_low_speed_brake_mode': lsb.read_low_speed_brake_mode}
  helper = ast.parse((LIB / 'drive_helpers.py').read_text(encoding='utf-8'))
  calc = next(n for n in helper.body if isinstance(n, ast.FunctionDef) and n.name == 'get_accel_from_plan')
  exec(compile(ast.Module(body=[calc], type_ignores=[]), str(LIB / 'drive_helpers.py'), 'exec'), ns)
  update = planner_methods()['update']

  def calls_plan(node):
    return isinstance(node, ast.Assign) and isinstance(node.value, ast.Call) and \
      getattr(node.value.func, 'id', None) == 'get_accel_from_plan' and \
      any(isinstance(t, ast.Tuple) and t.elts[0].id == 'output_a_target_base' for t in node.targets)

  def calls_method(node, name):
    return isinstance(node, ast.Expr) and isinstance(node.value, ast.Call) and \
      isinstance(node.value.func, ast.Attribute) and node.value.func.attr == name

  lo = next(i for i, n in enumerate(update.body) if calls_plan(n))
  # the last step of update to set shouldStop and aTarget, right after the signal start guard; only the lines that
  # remember the final output for the next plan (Lead2Predecel, CutInEarlyBrake) come after it
  i_hook = next(i for i, n in enumerate(update.body) if isinstance(n, ast.If) and isinstance(n.test, ast.Attribute)
                and n.test.attr == 'bolt_camera_long')
  hook = update.body[i_hook]
  assert calls_method(update.body[i_hook - 1], 'apply_signal_start_guard')
  tail = update.body[i_hook + 1:]
  assert [ast.unparse(n).split(' = ')[0] for n in tail[:2]] == ['self.lead2_predecel_previous', 'self.cutin_early_previous']
  # the openpilot 1.0 structure (ExperimentalAutospeed) then only integrates that final output into its own state
  assert len(tail) == 3 and isinstance(tail[2], ast.If) and ast.unparse(tail[2].test) == 'self.e2e_1p0'
  assert [ast.unparse(t.targets[0]) for t in tail[2].body] == ['self.v_desired_filter.x', 'self.a_desired']
  file = str(LIB / 'longitudinal_planner.py')
  plan_code = compile(ast.Module(body=[update.body[lo]], type_ignores=[]), file, 'exec')
  hook_code = compile(ast.Module(body=[hook], type_ignores=[]), file, 'exec')

  def step(state, accels, *, v, speeds=None, final=None, stop=None, v_stopping=.05):
    """-> (published aTarget, aTargetBase, shouldStop, vTargetNow), get_accel_from_plan's own answer.
    final: aTarget before the hook (lead preview, e2e blend, signal prepare; None: the plan's); stop: the final
    shouldStop (None: the plan's)."""
    if speeds is None:  # a plan consistent with its accelerations
      speeds = v + np.concatenate([[0.], np.cumsum(np.diff(TIMES) * (np.array(accels[1:]) + np.array(accels[:-1])) / 2)])
    state.v_desired_trajectory, state.a_desired_trajectory = np.array(speeds), np.array(accels)
    ns.update(self=state, sm={'carState': SimpleNamespace(vEgo=v)}, action_t=ACTION_T, vEgoStopping=v_stopping,
              CONTROL_N_T_IDX=TIMES)
    exec(plan_code, ns)
    state.output_a_target_base = ns['output_a_target_base']
    state.output_a_target = state.output_a_target_base if final is None else final
    state.output_should_stop = ns['output_should_stop_mpc'] if stop is None else stop
    state.output_v_target_now = ns['output_v_target_mpc']
    exec(hook_code, ns)
    plain = ns['get_accel_from_plan'](state.v_desired_trajectory, state.a_desired_trajectory, TIMES, action_t=ACTION_T,
                                      vEgoStopping=v_stopping)
    return (state.output_a_target, state.output_a_target_base, state.output_should_stop,
            state.output_v_target_now), plain

  return step


def planner(camera_long=True, value=None):
  return SimpleNamespace(bolt_camera_long=camera_long, bolt_low_speed_brake=lsb.BOLT_LOW_SPEED_BRAKE_DEFAULT,
                         bolt_low_speed_brake_count=0, params=Store(value))


BUILDING = [float(np.interp(t, [0., 1.5], [-.1, -.9])) for t in TIMES]  # braking that builds up


def unchanged(out, plain):
  return out[0] == plain[0] and out[1:] == plain[:3]


@pytest.mark.parametrize('value', [None, 1, 2])
def test_bolt_brakes_with_the_plan_ahead(planner_step, value):
  (a_target, base, should_stop, v_target), plain = planner_step(planner(value=value), BUILDING, v=5 / 3.6)
  assert a_target == pytest.approx(float(np.interp(ACTION_T + .6, TIMES, BUILDING)))
  assert a_target < plain[0]
  assert (base, should_stop, v_target) == plain[:3]  # aTargetBase, shouldStop and the target speed stay the plan's


def test_off_or_other_cars_keep_the_plan(planner_step):
  assert unchanged(*planner_step(planner(value=0), BUILDING, v=5 / 3.6))
  other = planner(camera_long=False, value=2)
  assert unchanged(*planner_step(other, BUILDING, v=5 / 3.6))
  assert other.params.reads == 0 and other.bolt_low_speed_brake_count == 0


def test_faster_or_accelerating_keeps_the_plan(planner_step):
  assert unchanged(*planner_step(planner(), BUILDING, v=30 / 3.6))
  assert unchanged(*planner_step(planner(), [.8] * 17, v=5 / 3.6))


def test_a_stop_end_is_not_braked_harder(planner_step):
  """Codex review R1: a stop ending at 0.84 s interpolates -0.43 at 0.85 s between the grid points around it; the plan's
  speed there (about 0) keeps the plan's target, so LongControl's stopping inherits nothing stronger."""
  stop_t = .84
  accels = [-.7 if t < stop_t else 0. for t in TIMES]
  speeds = [max(0., .7 * (stop_t - t)) for t in TIMES]
  assert float(np.interp(ACTION_T + .6, TIMES, accels)) < -.3
  assert unchanged(*planner_step(planner(), accels, v=.6, speeds=speeds))  # 2.2 km/h: EARLY would look ahead 0.6 s


def test_not_once_the_plan_says_stop(planner_step):
  """shouldStop with the plan still above the fade speed (a high VEgoStopping): no EARLY."""
  speeds = [1.15 - .1 * t for t in TIMES]
  out, plain = planner_step(planner(), BUILDING, v=5 / 3.6, speeds=speeds, v_stopping=1.2)
  assert plain[1] and unchanged(out, plain)
  out, plain = planner_step(planner(), BUILDING, v=5 / 3.6, speeds=speeds, v_stopping=.5)  # the same plan, no stop
  assert not plain[1] and out[0] < plain[0]


@pytest.mark.parametrize('final', [None, -.267])
def test_not_when_the_model_or_the_signal_guard_stops(planner_step, final):
  """Codex review R2: the final shouldStop can also come from the model (blended) or the signal start guard (which
  also caps aTarget at 0); the MPC's alone is not enough."""
  out, plain = planner_step(planner(), BUILDING, v=5 / 3.6, final=final, stop=True)
  assert not plain[1]  # the MPC's plan alone would not stop
  assert out[0] == (plain[0] if final is None else final) and out[2]


def test_the_stronger_of_it_and_the_target_so_far(planner_step):
  """Codex review R1/R2: the lead preview, the e2e blend and the signal prepare work from the plan's target and only
  their result meets EARLY, so nothing is stacked; the stronger of the two is published."""
  (early_only, *_), plain = planner_step(planner(), BUILDING, v=5 / 3.6)
  assert early_only < plain[0]
  stronger = early_only - .2
  assert planner_step(planner(), BUILDING, v=5 / 3.6, final=stronger)[0][0] == stronger
  weaker = (early_only + plain[0]) / 2
  assert planner_step(planner(), BUILDING, v=5 / 3.6, final=weaker)[0][0] == pytest.approx(early_only)
  # without EARLY (faster) a target so far, even one easing off above the plan's, is kept as it is
  (a_target, *_), plain = planner_step(planner(), BUILDING, v=30 / 3.6, final=-.05)
  assert a_target == -.05


def test_setting_is_read_once_a_second(planner_step):
  state = planner(value=0)
  for _ in range(20):
    planner_step(state, BUILDING, v=5 / 3.6)
  assert state.params.reads == 1
  state.params.value = 2  # takes effect at the next read, within a second (20 planner steps)
  out, plain = planner_step(state, BUILDING, v=5 / 3.6)
  assert state.params.reads == 2 and out[0] < plain[0]
  state.params.value = b'garbage'  # unreadable: the default
  for _ in range(20):
    out, plain = planner_step(state, BUILDING, v=5 / 3.6)
  assert state.params.reads == 3 and out[0] < plain[0]
