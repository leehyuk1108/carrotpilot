"""Execute the production MPC update with a recording solver on Windows too."""

import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_cutout import cutout_obstacle_relief
from openpilot.selfdrive.controls.lib.longitudinal_gap_recovery import LeadGapState, gap_reference, displayed_follow_distance
from openpilot.selfdrive.controls.lib.longitudinal_braking_gap import LeadComfortState, braking_gap_reference, comfort_path_has_reserve
from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import GapLead, LaneChangeGapPlan
from openpilot.selfdrive.controls.lib.longitudinal_preview import LeadAccelResponseState, get_lead_accel_mpc_request
from openpilot.selfdrive.carrot.traffic_stop import get_traffic_stop_distance_adjust, get_traffic_stop_obstacle_distance


def run_update(*, confidence=0., mode="acc", reset=False, enabled=True, second_distance=100., stop_x=1000., lane_change=None, selected_status=True,
               lead_tau=None, jerk_factor=1., comfort_brake=2.5, t_follow=1.45, accel_min=None, a_ego=0., lead_distance=25.,
               lead_speed=14., max_a=1.5, v_cruise=20., before=None):
  path = Path(__file__).resolve().parents[2] / "controls/lib/longitudinal_mpc_lib/long_mpc.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  mpc = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "LongitudinalMpc")
  methods = [node for node in mpc.body if isinstance(node, ast.FunctionDef)
             and node.name in ("update", "update_predicted_danger_margin", "process_lead", "extrapolate_lead", "set_weights", "limit_signal_stop")]
  helpers = [node for node in tree.body if isinstance(node, ast.FunctionDef)
             and node.name in ("get_stopped_equivalence_factor", "get_safe_obstacle_distance", "desired_follow_distance", "get_a_change_cost")]
  times = np.array([10.*(i/12)**2 for i in range(13)])
  namespace = {"np": np, "log": NS(LongitudinalPersonality=NS(standard=1)),
                   "COMFORT_BRAKE": 2.5, "STOP_DISTANCE": 6., "ACCEL_MIN": -3.5, "N": 12, "SIGNAL_STOP_RELEASE_JERK": 1.5, "SIGNAL_STOP_LEAD_MARGIN": .5,
                   "T_IDXS": times, "T_DIFFS": np.diff(times, prepend=0.),
                   "FCW_IDXS": times<5., "PRED_DANGER_IDXS": (times>.2)&(times<3.),
                   "SOURCES": ["lead0", "lead1", "cruise", "e2e"], "LEAD_DANGER_FACTOR": .8,
                   "A_CHANGE_COST_STARTING": 10., "COST_E_DIM": 5, "CRASH_DISTANCE": .25,
                   "A_CHANGE_COST": 200., "X_EGO_OBSTACLE_COST": 5.,
                   "X_EGO_COST": 0., "V_EGO_COST": 0., "A_EGO_COST": 0.,
                   "LIMIT_COST": 1e6, "DANGER_ZONE_COST": 100., "LEAD_ACCEL_TAU": 1.5,
                   "LEAD_ACCEL_MIN_TRACK_FRAMES": 3,
                   "gap_reference": gap_reference, "displayed_follow_distance": displayed_follow_distance,
                   "braking_gap_reference": braking_gap_reference,
                   "comfort_path_has_reserve": comfort_path_has_reserve,
                   "get_lead_accel_mpc_request": get_lead_accel_mpc_request,
                   "get_traffic_stop_distance_adjust": get_traffic_stop_distance_adjust,
                   "get_traffic_stop_obstacle_distance": get_traffic_stop_obstacle_distance,
                   "cutout_obstacle_relief": cutout_obstacle_relief, "LaneChangeGapPlan": LaneChangeGapPlan}
  jerk_cost = next(node for node in tree.body if isinstance(node, ast.Assign)
                   and any(isinstance(target, ast.Name) and target.id == 'J_EGO_COST' for target in node.targets))
  exec(compile(ast.Module(body=[jerk_cost]+helpers+methods, type_ignores=[]), str(path), "exec"), namespace)
  lead = NS(status=selected_status, radar=True, radarTrackId=50, dRel=lead_distance, vRel=-1., vLead=lead_speed,
            aLeadK=-.5 if lead_tau is None else -2., aLeadTau=1.5 if lead_tau is None else lead_tau,
            modelProb=.99, cutOutTime=1., cutOutConfidence=confidence)
  second = NS(**(vars(lead) | {"dRel": second_distance, "radarTrackId": 51, "cutOutConfidence": 0.}))
  carrot = NS(comfort_brake=comfort_brake, stop_distance=6., v_cruise=v_cruise, stop_dist=stop_x, mode=mode, myDrivingMode=3,
              trafficStopDistanceAdjust=0., trafficStopModelLeadOffset=0., leadAccelResponse=0, signal_stop_accel_min=accel_min,
              get_T_FOLLOW=lambda *a, **kw:t_follow, jerk_factor=jerk_factor)
  if lane_change is not None:
    carrot.lane_change_gap = lane_change
    carrot.dynamicTFollowLC = .9
  self = NS(dt=.05, j_ego_cost=namespace['J_EGO_COST'], lead_response_state=LeadAccelResponseState(), x0=np.array([0., 15., a_ego]), source="lead0",
            mode=mode, max_a=max_a, signal_stop_brake=before, a_solution=np.full(13, a_ego), cruise_min_a=-1.2,
            lead_gap_states=(LeadGapState(), LeadGapState()), lead_gap_margins=np.zeros((13,2)),
            lead_comfort_states=(LeadComfortState(), LeadComfortState()),
            params=np.zeros((13,8)), prev_a=np.zeros(13), yref=np.zeros((13,6)),
            solver=NS(set=lambda *a:None), set_weights=lambda *a,**kw:None, crash_cnt=0,
            x_sol=np.column_stack([15.*times, np.full(13,15.), np.zeros(13)]), run=lambda:None)
  def process_lead(l):
    distance, speed = (l.dRel, l.vLead) if l.status else (50., 25.)
    return np.column_stack([distance + speed * times, np.full(13, speed)]), speed
  self.process_lead = process_lead
  self.weight_calls = []
  self.limit_signal_stop = lambda *args:namespace['limit_signal_stop'](self, *args)
  self.set_cost_weights = lambda *args:self.weight_calls.append(args)
  self.set_weights = lambda *args, **kwargs:namespace['set_weights'](self, *args, **kwargs)
  if lead_tau is not None:
    self.extrapolate_lead = namespace['extrapolate_lead']
    self.process_lead = lambda lead:namespace['process_lead'](self, lead)
  self.update_predicted_danger_margin=lambda *a:namespace["update_predicted_danger_margin"](self,*a)
  arrays=[np.zeros(13) for _ in range(4)]
  namespace["update"](self, carrot, reset, NS(leadOne=lead, leadTwo=second), v_cruise, *arrays, cutout_relief_enabled=enabled)
  return self, times


@pytest.mark.parametrize('jerk_factor,comfort_brake,t_follow', [(.5, 2., .9), (1., 2.5, 1.45), (2., 3., 2.)])
def test_faster_lead_decay_attack_changes_obstacle_not_configured_comfort(jerk_factor, comfort_brake, t_follow):
  from openpilot.selfdrive.carrot.radar_motion.lead_dynamics import LeadAccelTau

  state = LeadAccelTau()
  for i in range(6):
    state.update(-2., -4., i * .05)
  settings = {'jerk_factor': jerk_factor, 'comfort_brake': comfort_brake, 't_follow': t_follow, 'enabled': False}
  baseline, _ = run_update(lead_tau=1.5 * .9**6, **settings)
  changed, _ = run_update(lead_tau=state.tau, **settings)
  # Execute production obstacle extrapolation and the MPC update/weight code.
  # The recording solver cannot establish closed-loop braking or ride comfort.
  assert np.any(changed.params[:,2] < baseline.params[:,2])
  assert np.all(changed.params[:,2] <= baseline.params[:,2])
  np.testing.assert_array_equal(changed.params[:,[0,1,3,4,5,6,7]], baseline.params[:,[0,1,3,4,5,6,7]])
  assert changed.weight_calls == baseline.weight_calls
  assert changed.a_change_cost == baseline.a_change_cost
  assert changed.jerk_cost_factor == baseline.jerk_cost_factor


def test_lane_change_metadata_never_adds_a_braking_obstacle():
  target = GapLead(70, 8., -3.5, -5., 10., -1.)
  changed, _ = run_update(lane_change=LaneChangeGapPlan(True, 50, (target,)))
  baseline, _ = run_update()
  np.testing.assert_array_equal(changed.params, baseline.params)
  assert changed.source == baseline.source


def test_lane_change_never_stacks_old_cutout_relief():
  baseline, _ = run_update(lane_change=LaneChangeGapPlan(active=True))
  changed, _ = run_update(confidence=1., lane_change=LaneChangeGapPlan(active=True))
  np.testing.assert_array_equal(changed.params, baseline.params)


def test_acc_changes_only_post_clearance_obstacle_and_keeps_collision_diagnostics():
  baseline, times = run_update()
  changed, _ = run_update(confidence=1.)
  np.testing.assert_array_equal(changed.params[times<=1.3], baseline.params[times<=1.3])
  assert np.any(changed.params[:,2] > baseline.params[:,2])
  np.testing.assert_array_equal(changed.params[:,[0,1,3,4,5,6,7]], baseline.params[:,[0,1,3,4,5,6,7]])
  assert changed.predicted_danger_margin == baseline.predicted_danger_margin
  assert changed.crash_cnt == baseline.crash_cnt


@pytest.mark.parametrize("kwargs", ({"mode": "blended"}, {"reset": True}, {"enabled": False}, {"second_distance": 10.}, {"stop_x": 5.}))
def test_other_obstacles_modes_and_disengagement_keep_control(kwargs):
  baseline, _ = run_update(**kwargs)
  changed, _ = run_update(confidence=1., **kwargs)
  np.testing.assert_array_equal(changed.params, baseline.params)


@pytest.mark.parametrize("gas,reset,force,stop,expected", ((False, False, False, False, True),
  (True, False, False, False, False), (False, True, False, False, False),
  (False, False, True, False, False), (False, False, False, True, False)))
def test_planner_blocks_relief_on_override_or_stopping(gas, reset, force, stop, expected):
  path = Path(__file__).resolve().parents[2] / "controls/lib/longitudinal_planner.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  expression = next(node.value for node in ast.walk(tree) if isinstance(node, ast.keyword) and node.arg == "cutout_relief_enabled")
  assert eval(compile(ast.Expression(expression), str(path), "eval"), {
    "reset_state": reset, "sm": {"carState": NS(gasPressed=gas)}, "force_slow_decel": force,
    "self": NS(output_should_stop=stop)}) == expected


@pytest.mark.parametrize("target", [
  GapLead(54, .024222489, -5.1492157, -22.24, 4.962929, 0.),
  GapLead(34, 12.730197, -5.1194372, -25.89, .2098045, 2.379832),
  GapLead(32, 14.815691, -5.0282063, -25.91, .1125565, 1.579011),
  GapLead(50, 13.482925, -5.2167411, -25.70, .0661392, 2.278994),
])
def test_recorded_roadside_returns_cannot_brake_without_selected_leads(target):
  # Recorded incident values, including near-zero longitudinal range and
  # stationary returns five metres to the right. Metadata cannot inject them.
  actual, _ = run_update(selected_status=False, lane_change=LaneChangeGapPlan(active=True, targets=(target,)))
  expected, _ = run_update(selected_status=False)
  np.testing.assert_array_equal(actual.params, expected.params)
  assert actual.source == expected.source == 'cruise'


def test_lead_mode_keeps_only_the_lead_obstacles():
  # openpilot 1.0 structure (ExperimentalAutospeed): set speed and model are planner candidates,
  # so the 'lead' MPC carries no cruise or traffic-stop obstacle and no model reference.
  lead, times = run_update(mode="lead", stop_x=5.)
  acc, _ = run_update(mode="acc", stop_x=5.)
  far, _ = run_update(mode="lead", stop_x=1000.)
  np.testing.assert_array_equal(lead.params, far.params)
  assert np.all(lead.params[:,2] >= acc.params[:,2]) and np.any(lead.params[:,2] > acc.params[:,2])
  assert lead.source == "lead0"
  np.testing.assert_array_equal(lead.params[:,5], np.full(13, .8))
  np.testing.assert_array_equal(lead.yref[:,1:4], np.zeros((13, 3)))
  assert lead.weight_calls == acc.weight_calls
  assert lead.predicted_danger_margin == acc.predicted_danger_margin


FAR = {"stop_x": 60., "lead_distance": 200., "second_distance": 200.}


def test_a_signal_stop_limits_the_braking_to_what_it_needs():
  """traffic_stop.py, SignalStopLine.accel_min: for the whole horizon, and from the present braking to that at the release jerk."""
  baseline, times = run_update(**FAR)
  assert baseline.source == 'e2e' and np.all(baseline.params[:,0] == -3.5) and baseline.signal_stop_brake is None
  for a_ego, now in ((0., -.8), (-.8, -.8), (-2., -1.925)):
    limited, _ = run_update(**FAR, accel_min=-.8, a_ego=a_ego)
    assert limited.signal_stop_brake == pytest.approx(now)
    np.testing.assert_allclose(limited.params[:,0], np.minimum(-.8, now + 1.5 * np.maximum(times - .5, 0.)))
    np.testing.assert_array_equal(limited.params[:,1:], baseline.params[:,1:])
  assert run_update(**FAR, accel_min=-.8, a_ego=-2., before=-1.2)[0].signal_stop_brake == pytest.approx(-1.125)  # the next frame
  assert run_update(**FAR, accel_min=-2.5, a_ego=-1., before=-1.)[0].signal_stop_brake == -2.5  # harder at once
  assert np.all(run_update(**FAR, accel_min=-4.8)[0].params[:,0] == -3.5)


@pytest.mark.parametrize("kwargs", (
  {"stop_x": 80.},  # a slower lead
  FAR | {"lead_distance": 65.6, "lead_speed": 0.}, FAR | {"lead_distance": 66., "lead_speed": 0.},  # one that stands there
  FAR | {"second_distance": 5.}, FAR | {"reset": True}, FAR | {"v_cruise": 14.9}, FAR | {"v_cruise": float("nan")},
  FAR | {"max_a": -.65}))  # the braking for a car that may cut in
def test_anything_else_to_brake_for_has_no_such_limit(kwargs):
  baseline, _ = run_update(**kwargs)
  limited, _ = run_update(**kwargs, accel_min=-.4, before=-1.)
  np.testing.assert_array_equal(limited.params, baseline.params)
  assert limited.signal_stop_brake is None


def test_a_car_standing_beyond_the_signal_stop_leaves_the_limit():
  limited, _ = run_update(**FAR | {"lead_distance": 66.2, "lead_speed": 0.}, accel_min=-.8)  # the obstacle for the stop is 65.6 m ahead
  assert limited.params[0,2] == pytest.approx(65.6, abs=.05) and limited.signal_stop_brake == -.8
