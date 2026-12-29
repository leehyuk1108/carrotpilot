import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car, custom
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.deceleration_source import deceleration_candidates


@pytest.mark.parametrize('source', ['cam', 'section', 'bump', 'police', 'waze', 'atc', 'atc2', 'hda',
                                   'hda_bump', 'school', 'hda_section', 'road', 'route', 'vturn'])
def test_candidate_preserves_unrounded_cap_and_endpoint(source):
  values = [(110.75, source), (200, 'road'), (250, 'vturn')]
  targets = {source: 80.25}
  candidates = deceleration_candidates(values[:1], targets)
  assert candidates == [{'source': source, 'speedKph': 110.75, 'targetKph': 80.25, 'distanceM': -1.0}]
  assert values[0] == (110.75, source) and targets[source] == 80.25


def test_distant_valid_event_is_not_a_neutral_cap():
  assert deceleration_candidates([(250., 'cam'), (200., 'road'), (250., 'vturn')], {'cam': 80., 'vturn': 250.}) == [
    {'source': 'cam', 'speedKph': 250., 'targetKph': 80., 'distanceM': -1.0},
  ]
  assert deceleration_candidates([(250., 'cam')], {}) == []
  assert deceleration_candidates([(70., 'vturn')], {'vturn': 0.})[0]['targetKph'] == 0.


@pytest.mark.parametrize('speed,target', [(0, 80), (-10, 80), (300, 80), (float('nan'), 80), (90, float('nan'))])
def test_invalid_candidate_is_not_a_display_event(speed, target):
  assert deceleration_candidates([(speed, 'cam')], {'cam': target}) == []


def test_display_candidates_survive_real_schema_round_trip_and_old_messages_are_empty():
  payload = deceleration_candidates([(110.75, 'cam'), (70, 'vturn')], {'cam': 80.25, 'vturn': 0.})
  message = custom.CarrotMan.new_message(desiredSource='cam', desiredSpeed=110, decelerationCandidates=payload)
  with custom.CarrotMan.from_bytes(message.to_bytes()) as reader:
    assert reader.desiredSpeed == 110 and reader.desiredSource == 'cam'
    assert reader.to_dict()['decelerationCandidates'] == payload
  assert list(custom.CarrotMan.new_message().decelerationCandidates) == []


def make_serv(monkeypatch, cls=None, **settings):
  values = {'AutoCurveSpeedLowerLimit': 20, 'MapTurnSpeedFactor': 100, 'IsMetric': 1,
            'AutoNaviSpeedCtrlMode': 3, 'AutoNaviSpeedCtrlEnd': 2, 'AutoNaviSpeedDecelRate': 100,
            'AutoNaviSpeedSafetyFactor': 100, 'AutoNaviSpeedBumpSpeed': 20, 'AutoNaviSpeedBumpTime': 2,
            'AutoTurnControlSpeedTurn': 30, 'AutoTurnControlTurnEnd': 4,
            'VehicleNaviCanControl': 1, 'VehicleSpeedCameraControlMode': 1, 'VehicleNaviSchoolZoneControl': 1,
            'AutoRoadSpeedLimitOffset': -1, **settings}

  class Params:
    def __init__(self, *_args):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  cls = cls or carrot_serv.CarrotServ
  monkeypatch.setitem(cls.__init__.__globals__, 'Params', Params)
  serv = cls()
  for name, replacement in {
    '_update_carrot_navi': lambda _sm: False,
    '_publish_model_route': lambda *_a: NS(generation=0),
    '_update_gps': lambda *_a: 0.,
    '_update_navigation_source': lambda: False,
    '_road_limit_speed_valid': lambda: True,
  }.items():
    monkeypatch.setattr(serv, name, replacement)

  class SubMaster(dict):
    alive = {'carState': True, 'selfdriveState': True}

  cs = car.CarState.new_message(vEgo=30., vCruise=120.)
  sm = SubMaster(carState=cs, selfdriveState=NS(distanceTraveled=0.))
  sent = {}
  pm = NS(send=lambda name, message: sent.update({name: message}))
  return serv, sm, pm, sent


def publish(serv, sm, pm, sent, **kwargs):
  serv.update_navi('', sm, pm, 250., [], [], 300., 'gpsLocationExternal', **kwargs)
  return sent['carrotMan'].carrotMan


def external_event(serv, kind=1, speed=80., distance=500.):
  serv.external_navigation_active = True
  serv.active_count = serv.active_sdi_count = 100
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = kind, speed, distance


@pytest.mark.parametrize('kind,source,final', [(1, 'cam', 80), (4, 'section', 80), (22, 'bump', 20),
                                            (100, 'police', 80), (101, 'waze', 80)])
def test_external_sources_publish_each_existing_endpoint(monkeypatch, kind, source, final):
  serv, sm, pm, sent = make_serv(monkeypatch)
  external_event(serv, kind, final)
  result = publish(serv, sm, pm, sent)
  candidate = result.decelerationCandidates[0]
  assert (candidate.source, candidate.targetKph) == (source, final)
  expected = final if kind == 4 else serv.calculate_current_speed(500, final, 2, 1)
  assert candidate.speedKph == pytest.approx(expected)
  assert result.desiredSpeed == min(200, int(expected))


def test_camera_disappears_and_new_camera_does_not_inherit_old_endpoint(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch)
  for speed, distance in [(80, 50), (60, 400), (60, 0)]:
    external_event(serv, speed=speed, distance=distance)
    result = publish(serv, sm, pm, sent)
    if distance:
      assert result.decelerationCandidates[0].targetKph == speed
    else:
      assert not list(result.decelerationCandidates)


@pytest.mark.parametrize('source,field,value,final', [
  ('hda', 'speedLimit', 80, 88), ('hda_bump', 'speedBumpDistance', 200, 20),
  ('school', 'schoolZoneActive', True, 30), ('hda_section', 'vehicleNaviSectionActive', True, 88),
])
def test_vehicle_sources_publish_safety_adjusted_or_configured_endpoint(monkeypatch, source, field, value, final):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoNaviSpeedSafetyFactor=110)
  cs = sm['carState']
  cs.vehicleNaviActive = True
  cs.vehicleNaviAvailable = True
  cs.vehicleNaviSpeed = 80
  if source == 'hda':
    cs.speedLimitDistance = 500
  setattr(cs, field, value)
  result = publish(serv, sm, pm, sent)
  candidates = {candidate.source: candidate for candidate in result.decelerationCandidates}
  assert candidates[source].targetKph == pytest.approx(final)


@pytest.mark.parametrize('enabled', [False, True])
def test_turn_candidates_use_their_own_final_targets_and_setting_gate(monkeypatch, enabled):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoTurnControl=2 if enabled else 0)
  external_event(serv)
  serv.xSpdDist = 0
  serv.xTurnInfo, serv.xDistToTurn = 1, 300
  serv.xTurnInfoNext, serv.xDistToTurnNext = 7, 500
  result = publish(serv, sm, pm, sent)
  candidates = {candidate.source: candidate for candidate in result.decelerationCandidates}
  if enabled:
    assert candidates['atc'].targetKph == serv.atcSpeed
    assert candidates['atc2'].targetKph != candidates['atc'].targetKph
  else:
    assert candidates == {}


@pytest.mark.parametrize('hipass', [0, 1])
def test_hi_pass_leaves_out_the_toll_gate_slowdown_and_nothing_else(monkeypatch, hipass):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoTurnControl=2, UseHiPass=hipass)
  serv.nRoadLimitSpeed = 50
  kinds = {info: serv.update_auto_turn(90., sm, info, 60., True) for info in range(1, 9)}
  toll, _type, toll_speed, _dist = kinds.pop(6)
  assert _type == 'straight' and toll_speed == (0 if hipass else 50) and (toll == 250) == bool(hipass)
  assert all(desired < 250 for desired, *_ in kinds.values())    # forks, turns, roundabouts and the arrival still slow down
  external_event(serv)
  serv.xSpdDist = 0
  serv.xTurnInfo, serv.xDistToTurn = 6, 60
  result = publish(serv, sm, pm, sent)
  assert ('atc' in {c.source for c in result.decelerationCandidates}) == (not hipass)


def test_road_and_curve_sentinels_are_hidden_but_real_road_limit_is_published(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoRoadSpeedLimitOffset=10, TurnSpeedControlMode=2)
  assert not list(publish(serv, sm, pm, sent).decelerationCandidates)
  external_event(serv)
  serv.xSpdDist = 0
  serv.nRoadLimitSpeed = 80
  result = publish(serv, sm, pm, sent)
  assert result.to_dict()['decelerationCandidates'] == [{'source': 'road', 'speedKph': 90., 'targetKph': 90., 'distanceM': -1.0}]


def test_curve_endpoints_are_scaled_with_their_caps_without_changing_winner(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, MapTurnSpeedFactor=80)
  serv.update_navi('', sm, pm, 100., [], [], 90., 'gpsLocationExternal', vturn_target=70., route_target=60.)
  result = sent['carrotMan'].carrotMan
  candidates = {candidate.source: candidate for candidate in result.decelerationCandidates}
  assert (result.desiredSource, result.desiredSpeed) == ('route', 72)
  assert (candidates['vturn'].speedKph, candidates['vturn'].targetKph) == (100., 70.)
  assert (candidates['route'].speedKph, candidates['route'].targetKph) == (72., 48.)


def man_method(name, namespace):
  # Exercise the production method without importing unrelated native servers.
  path = Path(carrot_serv.__file__).with_name('carrot_man.py')
  tree = ast.parse(path.read_text())
  klass = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'CarrotMan')
  method = next(node for node in klass.body if isinstance(node, ast.FunctionDef) and node.name == name)
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace[name]


@pytest.mark.parametrize('cap,raw_cap,final,expected', [(100, 100, 70, 70), (-100, 100, 70, 70),
                                                     (70, 100, 95, 0), (70, 70, 70, 70)])
def test_vision_endpoint_belongs_to_current_cap_not_held_other_geometry(cap, raw_cap, final, expected):
  method = man_method('vturn_speed', {'time': NS(monotonic=lambda: 1.),
                                    'curve_speed': lambda *_a, **_kw: NS(approach_kph=raw_cap, curve_kph=final)})
  man = NS(autoCurveSpeedFactor=1., carrot_serv=NS(autoCurveSpeedLowerLimit=20),
           vision_curve_speed=NS(update=lambda *_a, **_kw: cap), vturn_display_target=123.)
  class SM(dict):
    logMonoTime = {'modelV2': 1}
  cs = NS(vEgo=20, vCluRatio=1., aEgo=0.)
  assert method(man, cs, SM(modelV2=None)) == cap
  assert man.vturn_display_target == expected


def test_missing_model_clears_endpoint_without_changing_held_control_cap():
  method = man_method('carrot_curve_speed', {'time': NS(monotonic=lambda: 1.)})
  man = NS(carrot_curve_speed_params=lambda: None, vturn_display_target=80.,
           vision_curve_speed=NS(update=lambda *_a: 100.))
  sm = NS(alive={'carState': True, 'modelV2': False}, valid={'carState': True, 'modelV2': False})
  assert method(man, sm) == 100.
  assert man.vturn_display_target == 0.


@pytest.mark.parametrize('curvatures', [[0., 0., 1., 0.], [1., 0., 0., 0.], [0., 0., 0., 1.]])
def test_route_endpoint_tracks_selected_downstream_target_and_clears_offroad(curvatures):
  curves = iter(curvatures)
  line = NS(length=10 * (len(curvatures) + 7), interpolate=lambda d: NS(x=d, y=0))
  method = man_method('carrot_navi_route', {
    'np': np, 'SHAPELY_AVAILABLE': True, 'LineString': lambda _p: line,
    'get_path_after_distance': lambda *_a: ([(0, 0), (300, 0)], 0, (0, 0)),
    'gps_to_relative_xy': lambda *a: a[0], 'calculate_curvature': lambda *_a: next(curves),
    'V_CURVE_LOOKUP_BP': [0., 1.], 'V_CRUVE_LOOKUP_VALS': [100., 20.], 'NETWORK_ROUTES': ('network-v1',),
  })
  route = NS(source='network-v1', points=((0., 0.), (0., 300.)), dense=())
  man = NS(params=NS(get_bool=lambda _k: True), navi_route=None, navi_points=[], navi_points_start_index=0, sm={'carState': NS(vEgo=0.)},
           carrot_serv=NS(model_routes=NS(selected=route), vpPosPointLon=0., vpPosPointLat=0., bearing=0.,
                          nRoadLimitSpeed=0, autoNaviSpeedDecelRate=1., autoNaviSpeedCtrlEnd=2.))
  _, _, cap = method(man)
  assert man.route_display_target == 20.
  assert cap >= man.route_display_target
  assert (cap == 20.) == (curvatures[0] == 1.)
  man.params.get_bool = lambda _k: False
  assert method(man) == ([], [], 300)
  assert man.route_display_target == 0.


def turn_serv(monkeypatch, desire='turnRight', *, alive=True, valid=True, v_kph=28., engaged=True, **settings):
  # 12/17 Bolt EUV 9044720b: blinker right turns below 30 km/h with ATC off and the default 30 km/h curve floor.
  from openpilot.cereal import log
  settings = {'TurnSpeedControlMode': 2, 'AutoCurveSpeedLowerLimit': 30, 'AutoTurnControl': 0,
              'AutoTurnControlSpeedTurn': 20, **settings}
  serv, sm, pm, sent = make_serv(monkeypatch, **settings)
  sm['carState'] = car.CarState.new_message(vEgo=v_kph / 3.6, vCruise=40.)
  sm['carControl'] = car.CarControl.new_message(enabled=engaged)
  model = log.ModelDataV2.new_message()
  model.meta.desire = desire
  model.meta.desireState = state(right=1.) if desire == 'turnRight' else state(left=1.) if desire == 'turnLeft' else state()
  sm['modelV2'] = model
  sm.alive = dict(sm.alive, modelV2=alive, carControl=True)
  sm.valid = {'modelV2': valid, 'carState': True, 'carControl': True}
  sm.logMonoTime = {'modelV2': 0}
  return serv, sm, pm, sent


def publish_turn(serv, sm, pm, sent, vturn=25., at=None, desire=None, state=None, v_kph=None, gas=False, brake=False):
  model = sm.get('modelV2')
  if at is not None:
    sm.logMonoTime['modelV2'] = int(at * 1e9)
  if desire is not None:
    model.meta.desire = desire
  if state is not None:
    model.meta.desireState = state
  if v_kph is not None or gas or brake:
    v = v_kph if v_kph is not None else sm['carState'].vEgo * 3.6
    sm['carState'] = car.CarState.new_message(vEgo=v / 3.6, vCruise=40., gasPressed=gas, brakePressed=brake)
  serv.update_navi('', sm, pm, vturn, [], [], 300., 'gpsLocationExternal', vturn_target=vturn)
  return sent['carrotMan'].carrotMan


def state(left=0., right=0.):
  return [1. - left - right, left, right, 0., 0., 0., 0., 0.]


@pytest.mark.parametrize('desire', ['turnRight', 'turnLeft'])
def test_turn_desire_caps_speed_below_the_curve_floor(monkeypatch, desire):
  serv, sm, pm, sent = turn_serv(monkeypatch, desire)
  result = publish_turn(serv, sm, pm, sent)
  assert (result.desiredSource, result.desiredSpeed) == ('turn', 20)
  candidates = {c.source: c for c in result.decelerationCandidates}
  assert (candidates['turn'].speedKph, candidates['turn'].targetKph) == (20., 20.)


@pytest.mark.parametrize('desire,alive,valid,speed_turn,engaged', [
  ('none', True, True, 20, True), ('laneChangeRight', True, True, 20, True), ('keepRight', True, True, 20, True),
  ('turnRight', False, True, 20, True), ('turnRight', True, False, 20, True), ('turnRight', True, True, 0, True),
  ('turnRight', True, True, 20, False),
])
def test_no_turn_cap_without_a_live_engaged_turn_or_when_off(monkeypatch, desire, alive, valid, speed_turn, engaged):
  serv, sm, pm, sent = turn_serv(monkeypatch, desire, alive=alive, valid=valid, engaged=engaged,
                                 AutoTurnControlSpeedTurn=speed_turn)
  result = publish_turn(serv, sm, pm, sent)
  # Only the floored vision curve is left, as before. Disengaged, nothing asks automatic cruise to engage for it.
  assert (result.desiredSource, result.desiredSpeed) == ('vturn', 30)
  assert 'turn' not in {c.source for c in result.decelerationCandidates}


def test_turn_cap_without_model_in_submaster_keeps_old_behavior(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30, AutoTurnControlSpeedTurn=20)
  result = publish_turn(serv, sm, pm, sent)
  assert (result.desiredSource, result.desiredSpeed) == ('vturn', 30)


@pytest.mark.parametrize('v_kph,capped', [(29.9, True), (35., True), (39.9, True), (40.1, False), (60., False)])
def test_turn_cap_starts_only_below_the_entry_speed(monkeypatch, v_kph, capped):
  serv, sm, pm, sent = turn_serv(monkeypatch, v_kph=v_kph, AutoTurnControl=1)
  assert publish_turn(serv, sm, pm, sent, vturn=60.).desiredSource == ('turn' if capped else 'vturn')


def test_turn_cap_entry_speed_is_checked_until_it_starts_not_after(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch, v_kph=45.)
  assert publish_turn(serv, sm, pm, sent, vturn=60., at=0.).desiredSource == 'vturn'
  assert publish_turn(serv, sm, pm, sent, vturn=60., at=0.1, v_kph=38.).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, vturn=60., at=0.2, v_kph=42.).desiredSource == 'turn'


@pytest.mark.parametrize('setting,cap', [(5, 15), (10, 15), (15, 15), (25, 25)])
def test_turn_cap_never_below_steering_speed(monkeypatch, setting, cap):
  # GM steering drops out below 10-11 km/h: the turn cap keeps 15 km/h whatever the setting (0 still turns it off).
  serv, sm, pm, sent = turn_serv(monkeypatch, AutoTurnControlSpeedTurn=setting)
  assert publish_turn(serv, sm, pm, sent, vturn=40.).desiredSpeed == cap


@pytest.mark.parametrize('setting,speed', [(0, 0), (5, 15), (10, 15), (15, 15), (25, 25)])
def test_atc_turn_speed_never_below_steering_speed(monkeypatch, setting, speed):
  serv, sm, pm, sent = turn_serv(monkeypatch, 'none', AutoTurnControl=2, AutoTurnControlSpeedTurn=setting)
  for turn_info in (1, 2, 5):
    desired, _type, atc_speed, _dist = serv.update_auto_turn(28., sm, turn_info, 5., False)
    assert atc_speed == speed
    if speed:
      assert desired >= speed


def test_turn_cap_applies_with_atc_lane_change_only_mode(monkeypatch):
  # ATC mode 1 (lane change, no slowdown) still slows for the turn itself; 0 in AutoTurnControlSpeedTurn turns it off.
  serv, sm, pm, sent = turn_serv(monkeypatch, AutoTurnControl=1)
  assert publish_turn(serv, sm, pm, sent).desiredSpeed == 20


def test_turn_cap_holds_while_the_model_keeps_turning_after_the_desire_drops(monkeypatch):
  # 12/17 Bolt EUV turn 2: the desire lasted 0.34 s (dropped past 80 degrees of wheel), the turn about 3 s, the
  # model's right-turn state 0.15 on the first frame, 1.0 from the next to the apex, 0.57 then 0.29 as it straightened.
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=37.65, state=state(right=0.15)).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=37.84, state=state(right=1.)).desiredSource == 'turn'
  for t, p in ((37.99, 1.), (38.8, 0.99), (40.2, 0.97), (41.04, 0.57)):
    assert publish_turn(serv, sm, pm, sent, at=t, desire='none', state=state(right=p)).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=41.25, desire='none', state=state(right=0.29)).desiredSource == 'vturn'
  # Only a new turn desire starts it again.
  assert publish_turn(serv, sm, pm, sent, at=41.3, desire='none', state=state(right=0.9)).desiredSource == 'vturn'


def test_a_turn_cancelled_at_once_or_turned_into_a_lane_change_ends_the_cap(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=0., state=state(right=0.15)).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=0.05, desire='none', state=state(right=0.1)).desiredSource == 'vturn'
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=0.3, desire='laneChangeRight', state=state(right=0.9)).desiredSource == 'vturn'
  assert publish_turn(serv, sm, pm, sent, at=0.4, desire='none', state=state(right=0.9)).desiredSource == 'vturn'


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 1.5])
def test_turn_cap_is_not_held_by_an_invalid_model_state(monkeypatch, bad):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=0.1, desire='none', state=state(right=bad)).desiredSource == 'vturn'


def test_turn_cap_follows_the_turn_side_and_ends_on_its_own_state(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch, 'turnLeft')
  assert publish_turn(serv, sm, pm, sent, at=0., state=state(left=1.)).desiredSource == 'turn'
  # The other side's state does not hold a left turn.
  assert publish_turn(serv, sm, pm, sent, at=0.5, desire='none', state=state(right=0.9)).desiredSource == 'vturn'


def test_turn_cap_hold_after_the_desire_is_limited_but_a_long_desire_is_not(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  # A long wait in turn mode (desire on for 20 s) keeps the cap, and the hold counts from the desire's end.
  for t in (0., 10., 20.):
    assert publish_turn(serv, sm, pm, sent, at=t).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=20.05, desire='none', state=state(right=1.)).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=29.9, desire='none', state=state(right=1.)).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=30.1, desire='none', state=state(right=1.)).desiredSource == 'vturn'


def test_turn_cap_ends_when_the_model_goes_stale(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  sm.alive = dict(sm.alive, modelV2=False)
  assert publish_turn(serv, sm, pm, sent, at=0.1).desiredSource == 'vturn'
  sm.alive = dict(sm.alive, modelV2=True)
  assert publish_turn(serv, sm, pm, sent, at=0.2, desire='none', state=state(right=1.)).desiredSource == 'vturn'


def test_accelerator_during_turn_cap_holds_the_highest_speed_for_that_turn_only(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch, v_kph=28.)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  result = publish_turn(serv, sm, pm, sent, at=0.1, v_kph=25., gas=True)
  assert (result.desiredSource, result.desiredSpeed) == ('gas', 25)
  assert publish_turn(serv, sm, pm, sent, at=0.2, v_kph=27., gas=True).desiredSpeed == 27
  # Released: the floor stays while the turn lasts.
  assert (publish_turn(serv, sm, pm, sent, at=0.5, v_kph=26., desire='none', state=state(right=1.)).desiredSpeed) == 27
  # A turn to the other side starts over.
  result = publish_turn(serv, sm, pm, sent, at=0.6, desire='turnLeft', state=state(left=1.))
  assert (result.desiredSource, result.desiredSpeed) == ('turn', 20)


def test_brake_clears_the_turn_accelerator_floor(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch, v_kph=28.)
  publish_turn(serv, sm, pm, sent, at=0., gas=True)
  assert publish_turn(serv, sm, pm, sent, at=0.1).desiredSource == 'gas'
  assert publish_turn(serv, sm, pm, sent, at=0.2, brake=True).desiredSource == 'turn'


@pytest.mark.parametrize('source_last,turn_info,inherited', [
  ('atc', 2, True), ('atc', 1, False), ('atc', 4, False), ('atc2', 2, False), ('vturn', 2, False),
])
def test_turn_inherits_the_accelerator_floor_of_atc_only_for_the_same_turn(monkeypatch, source_last, turn_info, inherited):
  # Codex review 12/17: a floor taken for a left turn or a fork must not carry into a right turn.
  serv, sm, pm, sent = turn_serv(monkeypatch, 'none', v_kph=27.)
  serv.source_last, serv.gas_override_speed, serv.xTurnInfo = source_last, 27., turn_info
  serv._turn_desire_direction(sm)
  sm.logMonoTime['modelV2'] = 0
  sm['modelV2'].meta.desire = 'turnRight'
  sm['modelV2'].meta.desireState = state(right=1.)
  serv._turn_desire_direction(sm)
  assert serv.turn_cap_gas_floor == (27. if inherited else 0.)


@pytest.mark.parametrize('service,field', [('carState', 'alive'), ('carState', 'valid'),
                                           ('carControl', 'alive'), ('carControl', 'valid')])
def test_turn_cap_needs_live_vehicle_state_and_control(monkeypatch, service, field):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  getattr(sm, field)[service] = False
  assert serv._turn_desire_speed(sm) == 250.


def test_turn_accelerator_floor_never_lifts_a_vehicle_school_zone(monkeypatch):
  # Codex review 12/17: the pedal during a turn must not carry the car past a lower vehicle event (mode 1).
  serv, sm, pm, sent = turn_serv(monkeypatch, v_kph=27.)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  publish_turn(serv, sm, pm, sent, at=0.1, v_kph=34., gas=True)
  cs = car.CarState.new_message(vEgo=34. / 3.6, vCruise=40., vehicleNaviActive=True, vehicleNaviAvailable=True,
                                schoolZoneActive=True)
  sm['carState'] = cs
  result = publish_turn(serv, sm, pm, sent, at=0.2, vturn=50.)
  assert (result.desiredSource, result.desiredSpeed) == ('school', 30)


def e2e(sm, on=True):
  sm.alive = dict(sm.alive, longitudinalPlan=on)
  sm['longitudinalPlan'] = NS(e2eLong=on)


def test_e2e_camera_cap_is_published_for_cameras_only(monkeypatch):
  # Codex review 2026-12-21: the E2E cap comes from Carrot, which knows what each accelerator floor was taken against
  serv, sm, pm, sent = make_serv(monkeypatch)
  result = publish(serv, sm, pm, sent)
  assert (result.speedCameraKph, result.speedCameraSource) == (250., '')
  external_event(serv, 1, 80., 500.)
  result = publish(serv, sm, pm, sent)
  assert result.speedCameraSource == 'cam'
  assert result.speedCameraKph == float(int(serv.calculate_current_speed(500, 80, 2, 1)))
  external_event(serv, 22, 30., 200.)   # a bump is the model's
  result = publish(serv, sm, pm, sent)
  assert (result.speedCameraKph, result.speedCameraSource) == (250., '') and result.desiredSource == 'bump'


def hidden_camera_serv(monkeypatch):
  # a camera 10 m on, its hold merged under a bump 22 m on (the app moved on to the bump a few metres short of it)
  serv, sm, pm, sent = make_serv(monkeypatch)
  monkeypatch.setattr(serv, '_camera_pass_speed', lambda *_a: (63., 10., 1.))
  external_event(serv, 22, 30., 22.)
  sm['carState'].vEgo = 84 / 3.6
  return serv, sm, pm, sent


def test_hidden_camera_is_a_badge_only_while_e2e_drives_but_always_the_e2e_cap(monkeypatch):
  serv, sm, pm, sent = hidden_camera_serv(monkeypatch)
  result = publish(serv, sm, pm, sent)
  # ACC: as before 2026-12-21 (Codex review: a camera candidate changed ACC's badge and Navdy code)
  assert 'cam' not in [c.source for c in result.decelerationCandidates] and result.desiredSource == 'bump'
  assert (result.speedCameraKph, result.speedCameraSource) == (63., 'cam')
  e2e(sm)
  result = publish(serv, sm, pm, sent)
  cam = [c for c in result.decelerationCandidates if c.source == 'cam']
  assert len(cam) == 1 and cam[0].speedKph == 63. and cam[0].distanceM == 10.
  assert (result.speedCameraKph, result.speedCameraSource) == (63., 'cam')


def test_a_floor_taken_against_a_bump_never_lifts_the_camera(monkeypatch):
  # Codex review 2026-12-21: a press against the bump lifted the camera 63 -> 84 with 7 m still to go
  serv, sm, pm, sent = hidden_camera_serv(monkeypatch)
  e2e(sm)
  cs = sm['carState']
  for gas in (False, True, False):
    cs.gasPressed = gas
    result = publish(serv, sm, pm, sent)
  assert result.desiredSource == 'gas' and result.desiredSpeed == 84   # ACC's own floor, as before
  assert (result.speedCameraKph, result.speedCameraSource) == (63., 'cam')


@pytest.mark.parametrize('mode,expected', [(1, None), (2, 'gas')])
def test_the_cars_camera_is_lifted_only_by_its_own_mode_two_floor(monkeypatch, mode, expected):
  serv, sm, pm, sent = make_serv(monkeypatch, VehicleSpeedCameraControlMode=mode)
  e2e(sm)
  cs = sm['carState']
  cs.vehicleNaviActive = cs.vehicleNaviAvailable = True
  cs.speedLimit, cs.speedLimitDistance, cs.vEgo = 60, 120, 84 / 3.6
  for gas in (False, True, False):
    cs.gasPressed = gas
    result = publish(serv, sm, pm, sent)
  if expected:
    assert (result.speedCameraKph, result.speedCameraSource) == (84., 'gas')
  else:
    assert result.speedCameraSource == 'hda' and result.speedCameraKph < 84.
