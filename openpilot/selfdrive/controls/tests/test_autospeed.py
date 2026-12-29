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
  assert isinstance(update.body[lo + 1], ast.If) and 'e2e_1p0' in ast.unparse(update.body[lo + 1].test)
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


@pytest.mark.parametrize('e2e_1p0,reset_state,applied', [(False, False, False), (True, True, False), (True, False, True)])
def test_planner_applies_it_only_in_the_1p0_structure(e2e_1p0, reset_state, applied):
  rec = Recorder()
  m = model()
  m.action = SimpleNamespace(desiredAcceleration=.7)
  sm = {'modelV2': m, 'liveParameters': SimpleNamespace(roll=.01), 'selfdriveState': SimpleNamespace(personality=P.standard),
        'carState': SimpleNamespace(vEgo=12.)}
  state = SimpleNamespace(e2e_1p0=e2e_1p0, autospeed=rec)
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


def update_nodes():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update').body


@pytest.mark.parametrize('enabled,experimental,carrot_mode,expected_mode,structure', [
  (True, True, 'blended', 'lead', True),      # driver's experimental mode with the toggle
  (False, True, 'blended', 'blended', False),  # toggle off: blended as before
  (True, False, 'blended', 'blended', False),  # Carrot's own e2ePrepare blend without experimental mode
  (True, True, 'acc', 'lead', True),          # Carrot's start hold no longer takes the car from the model (2026-12-21)
  (True, False, 'acc', 'acc', False)])
def test_1p0_structure_only_in_the_drivers_experimental_mode(enabled, experimental, carrot_mode, expected_mode, structure):
  code = structure_block()
  state = SimpleNamespace(autospeed_enabled=enabled, e2e_1p0=False, mpc=SimpleNamespace(mode='blended'),
                          output_a_target=.3, a_cruise=-1., v_cruise_kph=90.)
  carrot = FakeCarrot(carrot_mode)
  exec(code, structure_ns(state, experimental, carrot=carrot))
  assert state.mpc.mode == expected_mode and state.e2e_1p0 is structure
  # Carrot's traffic light logic is off while the model drives (Codex review 2026-12-21)
  assert carrot.signals_off is structure
  # entering the structure restarts the set speed ramp from the last output, not a stale value
  assert state.a_cruise == (.3 if structure else -1.)
  state.output_a_target = -.2
  exec(code, structure_ns(state, experimental, carrot=carrot))
  assert state.a_cruise == (.3 if structure else -1.)


def structure_block():
  body = update_nodes()
  lo = next(i for i, n in enumerate(body) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'e2e_1p0_prev')
  hi = next(i for i, n in enumerate(body) if i > lo and isinstance(n, ast.If) and ast.unparse(n.test) == 'self.e2e_1p0')
  return compile(ast.Module(body=body[lo:hi + 1], type_ignores=[]), 'planner', 'exec')


class FakeCarrot:
  def __init__(self, mode='blended', capped=55.):
    self.mode, self.capped, self.signals_off = mode, capped, None

  def update(self, sm, v_cruise_kph, mode, *, signals_off=False):
    self.signals_off = signals_off
    return self.capped   # what Carrot's own caps made of the set speed


def structure_ns(state, experimental=True, carrot_man=None, set_kph=100., carrot=None):
  from openpilot.selfdrive.carrot.deceleration_source import speed_camera_kph
  return {'self': state, 'sm': {'selfdriveState': SimpleNamespace(experimentalMode=experimental)}, 'v_cruise_kph': set_kph,
          'carrot': carrot or FakeCarrot(), 'get_carrot_man': lambda sm: carrot_man, 'speed_camera_kph': speed_camera_kph,
          'E2E_HANDOVER_FRAMES': 20}


def candidate(source, kph):
  return SimpleNamespace(source=source, speedKph=kph, targetKph=0., distanceM=-1.)


def nav(candidates, desired=55., source='vturn', camera=(0., '')):
  return SimpleNamespace(decelerationCandidates=candidates, desiredSpeed=desired, desiredSource=source,
                         speedCameraKph=camera[0], speedCameraSource=camera[1])


@pytest.mark.parametrize('carrot_man,expected', [
  (nav([]), 100.),
  (nav([candidate('vturn', 40.), candidate('route', 45.), candidate('road', 50.), candidate('bump', 30.),
        candidate('atc', 35.), candidate('hda_bump', 30.), candidate('turn', 25.)]), 100.),   # left to the model
  (nav([candidate('cam', 72.), candidate('vturn', 40.)]), 72.),
  (nav([candidate('section', 84.), candidate('hda', 95.), candidate('school', 30.)]), 30.),
  (nav([candidate('police', 60.), candidate('waze', 66.), candidate('hda_section', 80.)]), 60.),
  (nav([candidate('cam:n', 60.)]), 60.),
  (nav([candidate('cam', 140.)]), 100.),          # a camera above the driver's set speed never raises it
  (nav([candidate('cam', float('nan')), candidate('cam', 0.), candidate('cam', 250.)]), 100.),
  # whole km/h, as Carrot's own desiredSpeed (Codex review 2026-12-21: 79.77 kept the -2.0 camera floor off)
  (nav([candidate('cam', 79.774734)]), 79.),
  # the cap Carrot publishes (2026-12-21) wins over the candidates: only it knows what an accelerator floor was taken
  # against, so ACC's floor over a curve or bump lifts nothing here (Codex review 2026-12-21)
  (nav([candidate('hda', 63.), candidate('vturn', 40.)], 84., 'gas'), 63.),
  (nav([candidate('hda', 63.)], 84., 'gas', camera=(84., 'gas')), 84.),
  (nav([candidate('bump', 38.9)], 84., 'gas', camera=(63., 'cam')), 63.),
  (nav([candidate('cam', 50.)], 50., 'cam', camera=(63.6, 'cam')), 63.),
  (nav([candidate('cam', 50.)], 50., 'cam', camera=(250., '')), 100.),
  (nav([], 84., 'gas'), 100.)])
def test_e2e_set_speed_is_the_drivers_capped_only_by_speed_cameras(carrot_man, expected):
  state = SimpleNamespace(autospeed_enabled=True, e2e_1p0=False, mpc=SimpleNamespace(mode='blended'),
                          output_a_target=0., a_cruise=0., v_cruise_kph=90.)
  exec(structure_block(), structure_ns(state, carrot_man=carrot_man))
  assert state.v_cruise_kph == pytest.approx(expected)
  # navigation lost: the driver's set speed
  exec(structure_block(), structure_ns(state, carrot_man=None))
  assert state.v_cruise_kph == pytest.approx(100.)
  # not E2E: Carrot's capped set speed as before
  exec(structure_block(), structure_ns(state, experimental=False, carrot_man=carrot_man))
  assert state.v_cruise_kph == pytest.approx(55.)


def test_e2e_keeps_carrots_caps_out_of_the_lead_mpc_and_the_output():
  src = (LIB / 'longitudinal_planner.py').read_text(encoding='utf-8')
  # the lead-only MPC gets openpilot 1.0's spacing, not Carrot's gap, braking, stop distance or jerk settings
  assert "spacing = StockLeadSpacing(carrot, sm['selfdriveState'].personality) if self.e2e_1p0 else carrot" in src
  assert 'spacing, reset_state, sm[\'radarState\'], v_cruise' in src
  assert 'jerk_factor=spacing.jerk_factor' in src and 'a_change_cost_starting=spacing.aChangeCostStarting' in src
  # no cut-in ceiling on the MPC, and Carrot's red-light start hold never vetoes the model's departure
  assert 'if not reset_state and not sm[\'carState\'].gasPressed and not self.e2e_1p0' in src
  assert 'if not self.e2e_1p0:   # the model decides when to go\n      self.apply_signal_start_guard(carrot, v_ego)' in src
  # GM's Lead2Predecel and CutInEarlyBrake let go at once, with no cap left easing out (Codex review 2026-12-21)
  assert 'self.lead2_predecel_enabled and not self.e2e_1p0 and not reset_state' in src
  assert 'self.cutin_early_enabled and not self.e2e_1p0 and not reset_state' in src
  assert 'longitudinalPlan.e2eLong = bool(self.e2e_1p0)' in src


class TFollowRecorder:
  def __init__(self):
    self.calls = []

  def get_T_FOLLOW(self, personality, v_ego, a_ego):
    self.calls.append((personality, v_ego, a_ego))
    return 9.


def test_stock_lead_spacing_is_openpilot_1p0s():
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc as lm
  # release 5df3948e: aggressive 1.25 s with half the jerk and change cost, 1.45 s for every other personality
  for personality, tf, jerk in ((P.aggressive, 1.25, .5), (P.standard, 1.45, 1.), (P.relaxed, 1.45, 1.),
                                (P.moreRelaxed, 1.45, 1.)):
    carrot = TFollowRecorder()
    s = lm.StockLeadSpacing(carrot, personality)
    assert s.get_T_FOLLOW(personality, 30., -1.) == tf and s.jerk_factor == jerk
    # Carrot's own following time keeps ramping, unused, for when ACC takes over again (Codex review 2026-12-21)
    assert carrot.calls == [(personality, 30., -1.)]
    assert (s.comfort_brake, s.stop_distance, s.aChangeCostStarting, s.leadAccelResponse) == (2.5, 6., 0., 0)
    assert s.lane_change_active is False


@pytest.mark.parametrize('mode,jerk,expected', [('lead', .5, 100.), ('lead', 1., 200.), ('acc', .5, 200.)])
def test_lead_mode_scales_the_change_cost_with_the_personality(mode, jerk, expected):
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc as lm
  mpc = lm.LongitudinalMpc(mode=mode)
  mpc.set_weights(prev_accel_constraint=True, jerk_factor=jerk)
  assert mpc.a_change_cost == pytest.approx(expected)


def selection():
  body = update_nodes()
  node = next(n for n in body if isinstance(n, ast.If) and ast.unparse(n.test) == "self.mpc.mode == 'acc'"
              and n.orelse and isinstance(n.orelse[0], ast.If) and ast.unparse(n.orelse[0].test) == 'self.e2e_1p0')
  return compile(ast.Module(body=[node], type_ignores=[]), 'planner', 'exec')


def run_selection(mpc=1., e2e=1., stop_mpc=False, stop_e2e=False, v_ego=20., v_cruise=30., set_kph=108., carrot_kph=108.,
                  a_cruise=0., prev=0., force=False):
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  state = SimpleNamespace(e2e_1p0=True, mpc=SimpleNamespace(mode='lead', source='lead0'), a_cruise=a_cruise,
                          v_cruise_kph=carrot_kph, v_desired_filter=SimpleNamespace(x=v_ego), dt=.05)
  ns = {n: getattr(lp, n) for n in ('np', 'math', 'get_cruise_accel', 'should_stop_1p0', 'A_CRUISE_MIN_E2E', 'A_FORCE_DECEL_MIN',
                                     'A_CRUISE_MIN', 'ACCEL_MIN', 'ACCEL_MAX')}
  ns |= {'self': state, 'output_a_target_mpc': mpc, 'output_should_stop_mpc': stop_mpc, 'output_v_target_mpc': v_ego + mpc * .3,
         'output_a_target_e2e': e2e, 'output_should_stop_e2e': stop_e2e, 'output_v_target_now_e2e': v_ego + e2e * .3,
         'force_slow_decel': force, 'v_cruise_kph': set_kph, 'v_cruise': v_cruise, 'v_ego': v_ego, 'action_t': .3,
         'a_target_prev': prev}
  exec(selection(), ns)
  return state, ns


def test_get_cruise_accel_is_openpilot_1p0():
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_cruise_accel, ACCEL_MAX
  j20 = np.interp(20., [0., 10., 25., 40.], [1.6, 1.2, .8, .6])
  assert get_cruise_accel(30., 20., 0., 0., .05) == pytest.approx(j20 * .05)    # rises at the jerk limit
  assert get_cruise_accel(50., 20., ACCEL_MAX, ACCEL_MAX, .05) == pytest.approx(ACCEL_MAX)  # capped
  assert get_cruise_accel(10., 20., -.5, -.5, .05) == pytest.approx(-.5)        # floor
  assert get_cruise_accel(10., 20., 0., -1.5, .05) == pytest.approx(-.5)        # follows a lower output down to the floor
  assert get_cruise_accel(20.2, 20., -1., -1., .05) == pytest.approx(-1. + j20 * .05)


@pytest.mark.parametrize('mpc,e2e,a_cruise,source', [(-.4, .8, 1., 'lead0'), (1., .3, 1., 'e2e'), (1., 1.2, .0, 'cruise')])
def test_1p0_takes_the_lowest_candidate(mpc, e2e, a_cruise, source):
  state, ns = run_selection(mpc=mpc, e2e=e2e, a_cruise=a_cruise, prev=a_cruise)
  lowest = min(mpc, e2e, state.a_cruise)
  assert ns['output_a_target'] == pytest.approx(lowest) and state.mpc.source == source
  assert ns['output_v_target_now'] == pytest.approx(20. + lowest * .3)


def test_1p0_should_stop_from_any_candidate_and_clip():
  assert run_selection(stop_e2e=True)[0].output_should_stop
  assert run_selection(stop_mpc=True)[0].output_should_stop
  assert not run_selection()[0].output_should_stop
  _, ns = run_selection(mpc=-9.)
  from openpilot.selfdrive.controls.lib.longitudinal_planner import ACCEL_MIN
  assert ns['output_a_target'] == ACCEL_MIN


@pytest.mark.parametrize('carrot_kph,force,floor', [(108., False, -.5), (60., False, -2.), (108., True, -1.2)])
def test_1p0_set_speed_floor(carrot_kph, force, floor):
  # the driver's own set speed eases at -0.5 like openpilot 1.0; Carrot's camera/map/traffic limits and forceDecel brake harder
  state, _ = run_selection(mpc=1., e2e=1., v_ego=40., v_cruise=0. if force else carrot_kph / 3.6, carrot_kph=carrot_kph,
                           force=force, a_cruise=-.4, prev=-3.)
  assert state.a_cruise == pytest.approx(floor)


def test_boost_is_off_for_a_plan_without_times():
  # a position with x but no t (simulator model) must not raise and must not boost
  ab = asp.AccelBoost(.05)
  plan = SimpleNamespace(position=SimpleNamespace(x=[0., 10., 300.], t=[]))
  for _ in range(40):
    assert ab.update(P.aggressive, plan, 10., .5, 0.) == pytest.approx(.5)


def test_1p0_survives_a_nan_set_speed_and_nan_candidates():
  state, ns = run_selection(v_cruise=float('nan'), a_cruise=float('nan'), prev=.2)
  assert np.isfinite(state.a_cruise) and np.isfinite(ns['output_a_target'])
  state, ns = run_selection(mpc=float('nan'), e2e=.4, a_cruise=1., prev=1.)
  assert ns['output_a_target'] == pytest.approx(.4) and state.mpc.source == 'e2e'
  state, ns = run_selection(mpc=float('nan'), e2e=float('nan'), v_cruise=float('nan'), a_cruise=float('nan'), prev=float('nan'))
  assert np.isfinite(ns['output_a_target'])


def test_e2e_publishes_none_of_carrots_traffic_light_logic():
  src = (LIB / 'longitudinal_planner.py').read_text(encoding='utf-8')
  # Carrot only watches the lights while E2E drives (Codex review 2026-12-21): GM's resume and pedal tap, the cruise's
  # traffic sign engage and the HUDs see none of it
  assert "longitudinalPlan.signalAssistAction = (0 if e2e else" in src
  assert "longitudinalPlan.trafficState = 0 if e2e else carrot.trafficState.value" in src
  assert "longitudinalPlan.xState = (2 if e2e and carrot.xState.name in E2E_MASKED_X_STATES else" in src
  from openpilot.selfdrive.carrot.carrot_functions import XState
  assert XState.e2eCruise.value == 2


def handover_planner(frames=20, a=.8):
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  return lp, SimpleNamespace(e2e_handover_frames=frames, output_should_stop=False, output_v_target_now=.7, output_a_target=a)


@pytest.mark.parametrize('x_state,v,gas,held', [('e2eStopped', 0., False, True), ('e2eStopped', .5, False, False),
                                               ('e2eStopped', 0., True, False), ('e2eCruise', 0., False, False),
                                               ('lead', 0., False, False)])
def test_acc_keeps_carrots_stop_while_the_mpc_settles_after_e2e(x_state, v, gas, held):
  # Codex review 2026-12-21: three cycles of shouldStop False and +1.0 m/s^2 after E2E ended at a standstill
  lp, state = handover_planner()
  sm = {'carState': SimpleNamespace(vEgo=v, gasPressed=gas)}
  carrot = SimpleNamespace(xState=SimpleNamespace(name=x_state))
  lp.LongitudinalPlanner.apply_e2e_handover_stop(state, sm, carrot)
  assert state.output_should_stop is held
  assert (state.output_v_target_now, state.output_a_target) == ((0., 0.) if held else (.7, .8))
  assert state.e2e_handover_frames == (19 if held else 0)


def test_the_handover_stop_lasts_one_second_at_most():
  lp, state = handover_planner(frames=1)
  sm = {'carState': SimpleNamespace(vEgo=0., gasPressed=False)}
  carrot = SimpleNamespace(xState=SimpleNamespace(name='e2eStopped'))
  lp.LongitudinalPlanner.apply_e2e_handover_stop(state, sm, carrot)
  assert state.output_should_stop and state.e2e_handover_frames == 0
  state.output_should_stop = False
  lp.LongitudinalPlanner.apply_e2e_handover_stop(state, sm, carrot)
  assert not state.output_should_stop
  assert lp.E2E_HANDOVER_FRAMES == 20


def test_leaving_e2e_starts_the_handover():
  state = SimpleNamespace(autospeed_enabled=True, e2e_1p0=True, mpc=SimpleNamespace(mode='lead'),
                          output_a_target=0., a_cruise=0., v_cruise_kph=90., e2e_handover_frames=0)
  exec(structure_block(), structure_ns(state, experimental=False))
  assert state.e2e_1p0 is False and state.e2e_handover_frames == 20
  exec(structure_block(), structure_ns(state, experimental=False))
  assert state.e2e_handover_frames == 20   # set on the change only; apply_e2e_handover_stop counts it down
