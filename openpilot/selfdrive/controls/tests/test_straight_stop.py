from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.straight_stop import StraightStopDamping


class Messages(dict):
  pass


@pytest.fixture
def approach():
  lane = NS(leftValid=True, rightValid=True, leftShapeValid=True, rightShapeValid=True,
            leftPositionM=-1.7, rightPositionM=1.7, leftHeadingRad=0., rightHeadingRad=0.,
            leftCurvatureInvM=0., rightCurvatureInvM=0.)
  cs = NS(vEgo=1.6, aEgo=-0.7, canValid=True, gearShifter='drive', gasPressed=False, standstill=False,
          steeringPressed=False, steeringAngleDeg=1., steeringRateDeg=0., yawRate=0., blinkerLever=0, stockLaneGeometry=lane)
  lead = NS(status=True, dRel=4., yRel=0., vLead=0.)
  model = NS(meta=NS(autoLaneChange=NS(raw=0)), velocity=NS(x=[0.] * 33), position=NS(y=[0.] * 33))
  sm = Messages(carState=cs, radarState=NS(leadOne=lead), modelV2=model)
  sm.alive = dict.fromkeys(sm, True)
  sm.valid = dict.fromkeys(sm, True)
  guard = StraightStopDamping()

  def step(ms, target=0.012, stale=''):
    now = 1_000_000_000 + ms * 1_000_000
    sm.logMonoTime = {name: now - (160_000_000 if name == stale else 0) for name in sm}
    lane.receivedMonoTime = now - (160_000_000 if stale == 'lane' else 0)
    return guard.update(sm, now, target)

  return NS(sm=sm, cs=cs, lane=lane, lead=lead, model=model, step=step)


def arm(a):
  for ms in range(0, 501, 10):
    a.cs.vEgo = 1.6 - ms / 1000.
    out = a.step(ms)
  assert out == pytest.approx(0.003)


@pytest.mark.parametrize('sign', [-1, 1])
def test_ramp_preserves_normal_tracking_and_turns(approach, sign):
  a = approach
  target = sign * 0.012
  for ms in range(0, 501, 10):
    a.cs.vEgo = 1.6 - ms / 1000.
    result = a.step(ms, target)
    if ms <= 200:
      assert result == target
    elif ms == 350:
      assert result == pytest.approx(sign * 0.0075)
  assert result == pytest.approx(sign * 0.003)
  assert a.step(510, sign * 0.001) == sign * 0.001
  assert a.step(520, sign * 0.020) == sign * 0.020
  assert a.step(530, target) == target


@pytest.mark.parametrize('group,attr,value', [
  ('cs', 'steeringPressed', True), ('cs', 'steeringAngleDeg', 9.), ('cs', 'vEgo', 1.0),
])
def test_cannot_arm_when_already_turning_or_crawling(approach, group, attr, value):
  a = approach
  setattr(getattr(a, group), attr, value)
  assert all(a.step(ms) == 0.012 for ms in range(0, 701, 10))


@pytest.mark.parametrize('group,attr,value', [
  ('cs', 'canValid', False), ('cs', 'gasPressed', True), ('cs', 'standstill', True), ('cs', 'gearShifter', 'reverse'),
  ('cs', 'vEgo', 2.3), ('cs', 'vEgo', 0.), ('cs', 'blinkerLever', 1), ('cs', 'aEgo', 0.),
  ('cs', 'yawRate', -0.03), ('cs', 'steeringRateDeg', 55.), ('cs', 'steeringAngleDeg', 31.),
  ('lane', 'leftValid', False), ('lane', 'rightShapeValid', False), ('lane', 'leftCurvatureInvM', 0.004),
  ('lane', 'rightHeadingRad', -0.05), ('lane', 'leftPositionM', -0.95), ('lane', 'leftPositionM', float('nan')),
  ('lead', 'status', False), ('lead', 'dRel', 11.), ('lead', 'vLead', 2.), ('lead', 'yRel', -1.),
])
def test_cancel_without_delay(approach, group, attr, value):
  a = approach
  arm(a)
  setattr(getattr(a, group), attr, value)
  assert a.step(510) == 0.012


@pytest.mark.parametrize('stale', ['lane', 'carState', 'modelV2', 'radarState'])
def test_stale_inputs_reset(approach, stale):
  arm(approach)
  assert approach.step(510, stale=stale) == 0.012
  assert approach.step(520) == 0.012


@pytest.mark.parametrize('reason', ['lane_change', 'model_turn', 'moving', 'short_plan', 'invalid', 'missing', 'control_gap'])
def test_not_a_confirmed_stop(approach, reason):
  a = approach
  arm(a)
  if reason == 'lane_change':
    a.model.meta.autoLaneChange.raw = 1
  elif reason == 'model_turn':
    a.model.position.y[24] = -0.4
  elif reason == 'moving':
    a.model.velocity.x[18] = 2.
  elif reason == 'short_plan':
    a.model.position.y.clear()
  elif reason == 'invalid':
    a.sm.valid['radarState'] = False
  elif reason == 'missing':
    a.sm.alive['modelV2'] = False
  assert a.step(610 if reason == 'control_gap' else 510) == 0.012


def test_driver_takeover_fades_only_on_straight_approach(approach):
  a = approach
  arm(a)
  a.cs.steeringPressed = True
  outputs = [a.step(ms) for ms in range(510, 1321, 10)]
  assert outputs[0] == pytest.approx(0.003)
  assert outputs == sorted(outputs)
  assert outputs[-2:] == [0.012, 0.012]


def test_turn_while_driver_takes_over(approach):
  a = approach
  arm(a)
  a.cs.steeringPressed = True
  assert a.step(510) == pytest.approx(0.003)
  a.cs.yawRate = 0.03
  assert a.step(520) == 0.012
