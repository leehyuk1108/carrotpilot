from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import noo_display as noo


def meta(command=10, distance=400., prediction=(.1, 0., .9, 0., 0.), **changes):
  return NS(**{'navInputCommand': command, 'navInputDistance': distance, 'desireState': prediction, 'leverTurn': False, 'laneChangeState': 'off', **changes})


def test_green_with_the_route_and_blinking_in_the_turn():
  state = noo.NooState()
  assert state.update(None, True, 0.) is None and state.update(meta(0), True, 0.) is None
  assert state.update(meta(), True, 1.) == noo.GREEN
  assert [state.update(meta(distance=30.), True, 2. + t) for t in (0., .5, .7, .9, 1.1)] == [noo.ORANGE, noo.ORANGE, None, None, noo.ORANGE]
  assert state.update(meta(distance=30.), False, 3.7) == noo.GREEN
  assert state.update(meta(distance=30.), True, 3.8) == noo.ORANGE  # begins visible again


@pytest.mark.parametrize('changes', [{'distance': 36.}, {'distance': -1.}, {'leverTurn': True}, {'laneChangeState': 'laneChangeStarting'},
                                     {'prediction': ()}, {'prediction': (.1, .9, 0., 0., 0.)}, {'prediction': (.1, 0., .3, .5, 0.)}, {'command': 8}])
def test_only_the_turn_the_route_asked_for_counts(changes):
  assert not noo.turning(meta(**{'distance': 20., **changes}))
  assert noo.turning(meta(distance=20.))


@pytest.mark.parametrize('service', ['carState', 'selfdriveState', 'carControl', 'modelV2'])
def test_only_a_live_model_while_steering(service):
  def sm():
    value = {'carState': NS(standstill=False), 'selfdriveState': NS(), 'carControl': NS(latActive=True), 'modelV2': NS(meta='meta')}
    return type('SM', (dict,), {})(value), {k: dict.fromkeys(value, v) for k, v in (('valid', True), ('alive', True), ('recv_frame', 7))}

  def look(**changes):
    value, state = sm()
    for name, change in changes.items():
      state[name][service] = change
    value.__dict__.update(state)
    return noo.steering_meta(value, 5)
  assert look() == ('meta', True)
  assert look(valid=False) == look(alive=False) == look(recv_frame=4) == look(recv_frame=0) == (None, False)
  value, state = sm()
  value.__dict__.update(state)
  value['carState'].standstill = True
  assert noo.steering_meta(value, 5) == ('meta', False)
  value['carControl'].latActive = False
  assert noo.steering_meta(value, 5) == (None, False)
