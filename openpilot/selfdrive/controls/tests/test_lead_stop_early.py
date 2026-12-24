import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib import lead_stop_early
from openpilot.selfdrive.controls.lib.lead_stop_early import STOP_ACCEL, LeadStopEarly, lead_stop_early_supported

DT = 0.05


def lead(d_rel=7.6, v_lead=0.0, *, track=7, status=True, radar=True):
  return SimpleNamespace(status=status, radar=radar, radarTrackId=track, dRel=d_rel, vLead=v_lead)


class Stop(LeadStopEarly):
  def __init__(self):
    super().__init__(DT)
    self.t = 100.

  def step(self, *, d_rel=7.6, v_lead=0.0, v_ego=0.45, a_target=-0.12, should_stop=False, allowed=True, radar_ok=True,
           age=0.02, t_radar=None, stopping_accel=-0.5, **kw):
    self.t += DT
    return self.update(allowed=allowed, v_ego=v_ego, a_target=a_target, should_stop=should_stop,
                       lead=lead(d_rel, v_lead, **kw), stop_distance=6.5, t_radar=self.t - age if t_radar is None else t_radar,
                       now=self.t, radar_ok=radar_ok, stopping_accel=stopping_accel)


def begun(**kw):
  stop = Stop()
  assert [stop.step(**kw) for _ in range(6)] == [None] * 6
  assert stop.step(**kw) == pytest.approx(-0.17)  # from the plan's -0.12 on, not in one step
  return stop


def never(**kw):
  stop = Stop()
  return all(stop.step(**kw) is None for _ in range(60))


def test_weak_creep_up_to_a_standing_lead_brakes_for_the_stop():
  # 00000341 21:27:02: 1.6 km/h, 7.6 m, plan -0.12; the plan's own stop came 1.8 s later
  stop = begun()
  assert [stop.step(v_ego=0.4) for _ in range(5)] == pytest.approx([-0.22, -0.27, -0.32, -0.35, -0.35])
  assert stop.step(v_ego=0.2, should_stop=True, a_target=-0.05) == pytest.approx(STOP_ACCEL)  # until LongControl takes it


def test_a_weaker_stopping_accel_is_kept():
  stop = begun(stopping_accel=-0.25)
  assert [stop.step(stopping_accel=-0.25) for _ in range(3)] == pytest.approx([-0.22, -0.25, -0.25])


@pytest.mark.parametrize('kw', [
  dict(v_ego=0.5), dict(v_ego=0.0), dict(v_ego=-0.1),  # still a real approach, already standing, rolling back
  dict(d_rel=8.1),                         # more than 1.5 m to go
  dict(a_target=-0.3), dict(a_target=.05), # a stop with real braking, or moving off
  dict(v_lead=0.2), dict(v_lead=-0.2),     # the lead moves
  dict(should_stop=True), dict(allowed=False), dict(status=False), dict(radar=False), dict(track=-1),
  dict(v_ego=float('nan')), dict(a_target=float('nan')), dict(d_rel=float('nan')),
  dict(radar_ok=False), dict(t_radar=100.), dict(age=0.5), dict(age=-0.1),  # nothing measured (again)
])
def test_nothing_else_begins_it(kw):
  assert never(**kw)


def test_one_measurement_read_again_and_again_is_not_a_standing_lead():
  stop = Stop()
  assert all(stop.step(t_radar=100.04) is None for _ in range(5))


def test_the_lead_must_have_stood_for_a_moment_on_one_track():
  stop = Stop()
  assert all(stop.step(track=track) is None for track in [1] * 6 + [2] * 6 + [3] * 6)
  assert stop.step(track=3) is not None
  stop = Stop()
  assert all(stop.step(v_lead=v) is None for v in ([0.0] * 6 + [0.2]) * 4)


def test_it_brakes_on_while_the_plan_would_creep_on():
  stop = begun()
  for v_ego, d_rel in ((0.3, 7.4), (0.2, 7.3), (0.1, 7.25), (0.05, 7.3)):
    assert stop.step(v_ego=v_ego, d_rel=d_rel, a_target=0.1) <= -0.2
  assert stop.step(v_ego=0.0, d_rel=7.25) is None  # and leaves the stand to the plan


@pytest.mark.parametrize('kw', [dict(v_lead=0.4), dict(d_rel=7.6), dict(allowed=False)])
def test_it_lets_go_when_the_lead_leaves_or_the_driver_takes_over(kw):
  stop = begun(d_rel=7.4)
  assert stop.step(d_rel=7.2, v_ego=0.2) is not None
  assert stop.step(**{'d_rel': 7.2, 'v_ego': 0.2, **kw}) is None


@pytest.mark.parametrize('kw', [dict(status=False), dict(radar=False, track=-1), dict(radar_ok=False), dict(age=0.5)])
def test_a_lead_lost_for_a_moment_changes_nothing_and_for_longer_ends_it(kw):
  stop = begun()
  assert [stop.step(**k) for k in (kw, {}, {})] == pytest.approx([-0.22, -0.27, -0.32])
  out = [stop.step(**kw) for _ in range(20)]
  assert out[4] == pytest.approx(STOP_ACCEL) and out[6:] == [None] * 14


def test_only_the_traverse_with_openpilot_longitudinal():
  def cp(name, op_long=True):
    return SimpleNamespace(carFingerprint=name, openpilotLongitudinalControl=op_long)

  assert lead_stop_early_supported(cp('CHEVROLET_TRAVERSE'))
  assert not lead_stop_early_supported(cp('CHEVROLET_TRAVERSE', False))
  assert not lead_stop_early_supported(cp('CHEVROLET_BOLT_EUV'))
  assert not lead_stop_early_supported(cp('CHEVROLET_MALIBU_HYBRID_CC'))


# the planner's side of it, from its source: the compiled MPC is not there on every machine
def hook():
  path = Path(lead_stop_early.__file__).with_name('longitudinal_planner.py')
  node = next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n, ast.FunctionDef) and n.name == 'apply_lead_stop_early')
  ns = {'time': SimpleNamespace(monotonic=lambda: math.nan), 'math': math, 'STOP_ACCEL': STOP_ACCEL}
  exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'), ns)
  return ns['apply_lead_stop_early']


class Planner:
  apply = hook()

  def __init__(self, e2e=False):
    self.lead_stop_early_supported, self.lead_stop_early, self.dt = True, LeadStopEarly(DT), DT
    self.lead_stop_early_count, self.lead_stop_early_accel, self.e2e_1p0 = 0, STOP_ACCEL, e2e
    self.lead_stop_early_published = 0.
    self.params = SimpleNamespace(get_float=lambda key: {'StoppingAccel': -50.}[key])
    self.coasting, self.coasting_target = SimpleNamespace(reset=lambda: None), 0.
    self.t = 100.

  def run(self, plan=-0.1, should_stop=False, gas=False, reset=False, valid=True, **kw):
    self.t += DT
    self.output_a_target, self.output_should_stop, self.a_desired = plan, should_stop, plan
    self.output_v_target_now, self.output_j_target_now = 0.37, 0.
    sm = SimpleNamespace(valid={'radarState': valid}, alive={'radarState': True})
    data = {'carState': SimpleNamespace(vEgo=0.38, gasPressed=gas, brakePressed=False),
            'radarState': SimpleNamespace(leadOne=lead(**kw), liveTracksMonoTime=int((self.t - 0.02) * 1e9))}
    sm = type('SM', (dict,), vars(sm))(data)
    self.apply(sm, SimpleNamespace(stop_distance=6.5), reset, now=self.t)
    return self.output_a_target


def test_the_planner_only_lowers_the_target_and_never_asks_for_the_stop_itself():
  p = Planner()
  out = [p.run() for _ in range(12)]
  assert out[:6] == [-0.1] * 6 and out[-1] == pytest.approx(STOP_ACCEL) and out == sorted(out, reverse=True)
  assert not p.output_should_stop and p.output_v_target_now <= 0.38 and p.a_desired == pytest.approx(STOP_ACCEL)
  assert p.run(radar=False, track=-1) == pytest.approx(STOP_ACCEL)  # a frame of vision only: no let-go, no start
  assert p.run(plan=-1.1) == -1.1 and p.a_desired == -1.1  # a stronger plan goes through as it is
  assert p.run(gas=True) == -0.1


@pytest.mark.parametrize('kw', [dict(gas=True), dict(reset=True), dict(valid=False)])
def test_the_planner_leaves_the_plan_alone(kw):
  p = Planner()
  assert {p.run(**kw) for _ in range(20)} == {-0.1}
  p = Planner(e2e=True)
  assert {p.run() for _ in range(20)} == {-0.1}


def test_a_radar_that_stops_measuring_is_a_lost_lead_after_the_same_time():
  """Codex review 2026-12-24: the age allowed and the time lost were added up to 0.52 s."""
  stop = begun()
  last = stop.t - 0.02
  while stop.step(t_radar=last) is not None:
    pass
  assert stop.t - last == pytest.approx(0.32)


def test_the_published_jerk_is_that_of_the_target():
  p = Planner()
  jerk = [(p.run(), p.output_j_target_now)[1] for _ in range(16)]
  assert min(jerk) == pytest.approx(-1.0) and jerk[-1] == pytest.approx(0.0)


def test_the_published_jerk_goes_on_from_a_stronger_plan():
  p = Planner()
  for _ in range(16):
    p.run()
  assert p.run(plan=-0.7) == -0.7
  assert p.run() == pytest.approx(STOP_ACCEL)
  assert p.output_j_target_now == pytest.approx((STOP_ACCEL + 0.7) / DT)  # Codex review 2026-12-24 R3: was 0
